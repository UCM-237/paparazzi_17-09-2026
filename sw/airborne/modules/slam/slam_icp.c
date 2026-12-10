/*
 * Copyright (C) 2026 UCM
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, write to
 * the Free Software Foundation, 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

/** @file modules/slam/slam_icp.c
 *  @brief Lidar odometry on board (see slam_icp.h).
 */

#include "modules/slam/slam_icp.h"
#include "modules/slam/slam_telemetry.h"
#include "modules/lidar/rplidar.h"
#include "modules/core/abi.h"
#include "modules/gps/gps.h"
#include "mcu_periph/sys_time.h"
#include "std.h"

#include <math.h>
#include <string.h>

/* The ICP is built in this translation unit, sized from the lidar: compiling
 * icp2d.c on its own would give it the default ICP2D_MAX_POINTS, and two
 * layouts of struct Icp2dScan in the same firmware. */
#define ICP2D_MAX_POINTS RPLIDAR_NB_BINS
#if RPLIDAR_NB_BINS > 360
#define ICP2D_HASH_SIZE 512
#endif
#include "modules/slam/icp2d.c"

/** Keyframe when the dead reckoning since the last one exceeds this translation [m] */
#ifndef SLAM_ICP_MIN_TRANSLATION
#define SLAM_ICP_MIN_TRANSLATION 0.3f
#endif

/** ... or this rotation [rad] */
#ifndef SLAM_ICP_MIN_ROTATION
#define SLAM_ICP_MIN_ROTATION 0.2f
#endif

/** Revolutions with fewer returns are skipped */
#ifndef SLAM_ICP_MIN_POINTS
#define SLAM_ICP_MIN_POINTS 20
#endif

/** Voxel of the downsampling [m] (0 = none) */
#ifndef SLAM_ICP_VOXEL
#define SLAM_ICP_VOXEL 0.05f
#endif

/** Usable ranges [m] */
#ifndef SLAM_ICP_RANGE_MIN
#define SLAM_ICP_RANGE_MIN RPLIDAR_MIN_RANGE
#endif
#ifndef SLAM_ICP_RANGE_MAX
#define SLAM_ICP_RANGE_MAX 12.f
#endif

/** ICP parameters (defaults of the offline SLAM) */
#ifndef SLAM_ICP_MAX_ITERATIONS
#define SLAM_ICP_MAX_ITERATIONS 30
#endif
#ifndef SLAM_ICP_MAX_CORRESPONDENCE_DIST
#define SLAM_ICP_MAX_CORRESPONDENCE_DIST 0.5f
#endif
#ifndef SLAM_ICP_INLIER_DIST
#define SLAM_ICP_INLIER_DIST 0.1f
#endif

/** ABI sender of the GPS (default: any) */
#ifndef SLAM_ICP_GPS_ID
#define SLAM_ICP_GPS_ID ABI_BROADCAST
#endif

/** The GPS speed is not extrapolated further than this after the last fix [s] */
#define SLAM_ICP_SPEED_MAX_AGE 0.5f

/** Results waiting to be sent */
#define SLAM_ICP_QUEUE 4

/** Source points (ICP) or normals (indexing) processed per event call: bounds the time taken
 *  from the main loop at each call */
#ifndef SLAM_ICP_STEP_POINTS
#define SLAM_ICP_STEP_POINTS 64
#endif

struct SlamIcp slam_icp;

/*************** dead reckoning ***************/

static abi_event gps_ev;
static float dist_at_fix;     ///< distance travelled at the last fix [m]
static float speed_at_fix;    ///< ground speed of the last fix [m/s]
static float time_at_fix;     ///< autopilot time of the last fix [s]
static bool have_fix = false;

static void gps_cb(uint8_t sender_id __attribute__((unused)), uint32_t stamp __attribute__((unused)),
                   struct GpsState *gps_s)
{
  float now = get_sys_time_float();
  float v = (gps_s->fix >= GPS_FIX_3D) ? gps_s->gspeed * 0.01f : 0.f;
  if (have_fix) {
    // trapezoid between consecutive fixes (as the linear interpolation of the offline SLAM)
    float dt = now - time_at_fix;
    if (dt > 0.f && dt < 2.f * SLAM_ICP_SPEED_MAX_AGE) {
      dist_at_fix += 0.5f * (speed_at_fix + v) * dt;
    }
  }
  speed_at_fix = v;
  time_at_fix = now;
  have_fix = true;
}

/** Distance travelled until now [m] */
static float distance_now(void)
{
  float dt = get_sys_time_float() - time_at_fix;
  if (dt < 0.f) { dt = 0.f; }
  if (dt > SLAM_ICP_SPEED_MAX_AGE) { dt = SLAM_ICP_SPEED_MAX_AGE; }
  return dist_at_fix + speed_at_fix * dt;
}

/** Relative pose after `distance` with a constant curvature turn of `dtheta` (as dead_reckoning.arc) */
static struct Icp2dPose arc(float dtheta, float distance)
{
  float half = 0.5f * dtheta;
  float chord = distance * ((fabsf(half) > 1e-6f) ? sinf(half) / half : 1.f);
  struct Icp2dPose p = { chord * cosf(half), chord * sinf(half), dtheta };
  return p;
}

/*************** ICP job ***************/

/** The job of a keyframe advances by steps, one per event call, so that the main loop
 *  (bare metal or not) is never blocked for long */
enum SlamIcpPhase {
  SLAM_ICP_IDLE,
  SLAM_ICP_MATCH,     ///< new keyframe against the previous one
  SLAM_ICP_INDEX      ///< new keyframe indexed as the next target
};

static const struct Icp2dConfig icp_config = {
  SLAM_ICP_MAX_ITERATIONS, SLAM_ICP_MAX_CORRESPONDENCE_DIST, 1e-5f, 10, SLAM_ICP_INLIER_DIST
};

/** The two scans: the previous keyframe (indexed, target) and the new one (source) */
#if USE_CHIBIOS_RTOS
/* 14 kB (360 bins) used only by the CPU: in the core-coupled RAM of the F4 (CCM, no DMA), which
 * leaves the main SRAM to the drivers and the SD card logger */
#include "mcu_periph/ram_arch.h"
static IN_FAST_SECTION_CLEAR(struct Icp2dScan scans[2]);
#else
static struct Icp2dScan scans[2];
#endif
static struct Icp2dScan *target = &scans[0];
static struct Icp2dScan *source = &scans[1];
static bool have_target = false;

static enum SlamIcpPhase phase = SLAM_ICP_IDLE;
static struct Icp2dMatch match;
static struct SlamIcpResult job;   ///< result being built
static uint32_t job_start_us;      ///< when the job started (latency)

/** The last SLAM_ICP_QUEUE results, for the telemetry: a ring numbered by queue_count; each link
 *  (radio, SD card, companion computer) reads it at its own pace, from its own position */
static struct SlamIcpResult queue[SLAM_ICP_QUEUE];
static uint32_t queue_count = 0;     ///< results pushed so far

static void push_result(const struct SlamIcpResult *r)
{
  queue[queue_count % SLAM_ICP_QUEUE] = *r;
  queue_count++;
}

/** One step of the job, timed */
static void job_step(void)
{
  uint32_t t0 = get_sys_time_usec();
  switch (phase) {
    case SLAM_ICP_MATCH:
      if (icp2d_match_step(&match, SLAM_ICP_STEP_POINTS)) {
        struct Icp2dResult res;
        if (icp2d_match_result(&match, &res)) {
          job.status = SLAM_ICP_OK;
          job.x = res.pose.x;
          job.y = res.pose.y;
          job.theta = res.pose.theta;
          job.inlier_ratio = res.inlier_ratio;
          job.rmse = res.rmse;
          job.conditioning = res.conditioning;
          job.iterations = (uint8_t)res.iterations;
        } else {
          job.status = SLAM_ICP_NO_MATCH;
        }
        // the new keyframe is the next target, matched or not (as the offline SLAM)
        icp2d_scan_index_start(source, SLAM_ICP_MAX_CORRESPONDENCE_DIST);
        phase = SLAM_ICP_INDEX;
      }
      break;
    case SLAM_ICP_INDEX:
      if (icp2d_scan_index_step(source, SLAM_ICP_STEP_POINTS)) {
        struct Icp2dScan *tmp = target;
        target = source;
        source = tmp;
        have_target = true;
        phase = SLAM_ICP_IDLE;
      }
      break;
    default:
      break;
  }
  uint32_t dt = get_sys_time_usec() - t0;
  job.cpu_us += dt;
  if (dt > job.max_step_us) { job.max_step_us = (uint16_t)Min(dt, UINT16_MAX); }
  if (phase == SLAM_ICP_IDLE) {
    job.latency_us = get_sys_time_usec() - job_start_us;
    if (job.cpu_us > slam_icp.max_cpu_us) { slam_icp.max_cpu_us = job.cpu_us; }
    if (job.max_step_us > slam_icp.max_step_us) { slam_icp.max_step_us = job.max_step_us; }
    slam_icp.last = job;
    push_result(&job);
  }
}

/** Start the job of a new keyframe: its scan now (one step), then match and index by steps */
static void job_start(const struct Icp2dPose *guess)
{
  job_start_us = get_sys_time_usec();
  icp2d_scan_from_ranges_mm(source, rplidar.scan.bins, RPLIDAR_NB_BINS, 0.f, -2.f * (float)M_PI / RPLIDAR_NB_BINS,
                            SLAM_ICP_RANGE_MIN, SLAM_ICP_RANGE_MAX, SLAM_ICP_VOXEL);
  job.nb_points = source->n;
  job.guess_x = guess->x;
  job.guess_y = guess->y;
  job.guess_theta = guess->theta;
  if (have_target) {
    icp2d_match_start(&match, source, target, guess, &icp_config);
    phase = SLAM_ICP_MATCH;
  } else {
    job.status = SLAM_ICP_FIRST;
    icp2d_scan_index_start(source, SLAM_ICP_MAX_CORRESPONDENCE_DIST);
    phase = SLAM_ICP_INDEX;
  }
  uint32_t dt = get_sys_time_usec() - job_start_us;
  job.cpu_us = dt;
  job.max_step_us = (uint16_t)Min(dt, UINT16_MAX);
}

/*************** keyframes ***************/

static uint32_t last_rev = 0;
static double kf_yaw_gyro;    ///< slam_telemetry.yaw_gyro at the last keyframe (clockwise)
static float kf_dist;         ///< distance at the last keyframe
static uint32_t kf_stamp_ms;
static uint16_t kf_duration_ms;
static bool have_keyframe = false;

/** New revolution: new keyframe? */
static void new_revolution(void)
{
  uint16_t returns = 0;
  for (uint16_t i = 0; i < RPLIDAR_NB_BINS; i++) {
    if (rplidar.scan.bins[i] != 0) { returns++; }
  }
  if (returns < SLAM_ICP_MIN_POINTS) {
    slam_icp.nb_sparse++;
    return;
  }

  // dead reckoning since the last keyframe, counter-clockwise
  double yaw = slam_telemetry.yaw_gyro;
  float dist = distance_now();
  struct Icp2dPose guess = { 0.f, 0.f, 0.f };
  if (have_keyframe) {
    guess = arc(-(float)(yaw - kf_yaw_gyro), dist - kf_dist);
    if (sqrtf(guess.x * guess.x + guess.y * guess.y) < SLAM_ICP_MIN_TRANSLATION &&
        fabsf(guess.theta) < SLAM_ICP_MIN_ROTATION) {
      return;
    }
  }
  if (phase != SLAM_ICP_IDLE) {
    slam_icp.nb_busy++;
    return;   // try again at the next revolution
  }

  memset(&job, 0, sizeof(job));
  job.kf_id = slam_icp.nb_keyframes;
  job.stamp_ms = rplidar.scan_stamp_ms;
  job.duration_ms = rplidar.scan_duration_ms;
  job.stamp_prev_ms = kf_stamp_ms;
  job.duration_prev_ms = kf_duration_ms;
  job.rmse = INFINITY;
  job_start(&guess);

  slam_icp.nb_keyframes++;
  kf_yaw_gyro = yaw;
  kf_dist = dist;
  kf_stamp_ms = rplidar.scan_stamp_ms;
  kf_duration_ms = rplidar.scan_duration_ms;
  have_keyframe = true;
}

void slam_icp_event(void)
{
  if (rplidar.nb_revs != last_rev) {
    last_rev = rplidar.nb_revs;
    new_revolution();   // starts a job, or counts a keyframe delayed by the running one
  } else if (phase != SLAM_ICP_IDLE) {
    job_step();
  }
}

/*************** telemetry ***************/

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"
#include "modules/datalink/telemetry_links.h"

static uint32_t queue_sent[TELEMETRY_LINKS_MAX];   ///< number of the next result to send, per link
static void *queue_devs[TELEMETRY_LINKS_MAX];

/** One result per call and link, oldest first; a link that falls more than SLAM_ICP_QUEUE behind
 *  loses the oldest (slam_icp.last is always the latest) */
static void send_slam_icp(struct transport_tx *trans, struct link_device *dev)
{
  int8_t link = telemetry_link_slot(queue_devs, TELEMETRY_LINKS_MAX, dev);
  if (link < 0) {
    return;
  }
  if (queue_count - queue_sent[link] > SLAM_ICP_QUEUE) {
    queue_sent[link] = queue_count - SLAM_ICP_QUEUE;
  }
  if (queue_sent[link] == queue_count) {
    return;
  }
  struct SlamIcpResult *r = &queue[queue_sent[link] % SLAM_ICP_QUEUE];
  pprz_msg_send_SLAM_ICP(trans, dev, AC_ID, &r->kf_id, &r->stamp_ms, &r->duration_ms,
                         &r->stamp_prev_ms, &r->duration_prev_ms, &r->x, &r->y, &r->theta,
                         &r->guess_x, &r->guess_y, &r->guess_theta, &r->inlier_ratio, &r->rmse,
                         &r->conditioning, &r->iterations, &r->nb_points, &r->status, &r->cpu_us,
                         &r->latency_us, &r->max_step_us, &slam_icp.nb_busy);
  queue_sent[link]++;
}
#endif

void slam_icp_init(void)
{
  memset(&slam_icp, 0, sizeof(slam_icp));
  last_rev = rplidar.nb_revs;
  AbiBindMsgGPS(SLAM_ICP_GPS_ID, &gps_ev, gps_cb);
#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_SLAM_ICP, send_slam_icp);
#endif
}
