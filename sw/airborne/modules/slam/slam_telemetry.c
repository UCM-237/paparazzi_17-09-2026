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

/** @file modules/slam/slam_telemetry.c
 *  @brief Telemetry of the raw sensors for offline SLAM (see slam_telemetry.h).
 */

#include "modules/slam/slam_telemetry.h"
#include "modules/core/abi.h"
#include "modules/gps/gps.h"
#include "mcu_periph/sys_time.h"
#include "math/pprz_algebra_int.h"
#include "state.h"

#if SITL
#include "nps_fdm.h"
#endif

/** ABI sender of the gyro (default: any) */
#ifndef SLAM_TELEMETRY_GYRO_ID
#define SLAM_TELEMETRY_GYRO_ID ABI_BROADCAST
#endif

/** ABI sender of the GPS (default: any) */
#ifndef SLAM_TELEMETRY_GPS_ID
#define SLAM_TELEMETRY_GPS_ID ABI_BROADCAST
#endif

/** Gyro samples further apart than this are not integrated [s] */
#define SLAM_GYRO_MAX_DT 0.1f

struct SlamTelemetry slam_telemetry;

static abi_event gyro_ev;
static abi_event gps_ev;
static struct GpsState last_fix;

static void gyro_cb(uint8_t sender_id __attribute__((unused)), uint32_t stamp, struct Int32Rates *gyro)
{
  float r = RATE_FLOAT_OF_BFP(gyro->r);
  if (slam_telemetry.nb_gyro > 0) {
    // unsigned difference: correct across the wrap of the 32-bit microsecond stamp
    float dt = (uint32_t)(stamp - slam_telemetry.gyro_stamp_us) * 1e-6f;
    if (dt > 0.f && dt < SLAM_GYRO_MAX_DT) {
      // trapezoidal integration
      slam_telemetry.yaw_gyro += 0.5 * (double)(r + slam_telemetry.gyro_r) * (double)dt;
    }
  }
  slam_telemetry.gyro_r = r;
  slam_telemetry.gyro_stamp_us = stamp;
  slam_telemetry.gyro_ms = get_sys_time_msec();
  slam_telemetry.nb_gyro++;
}

static void gps_cb(uint8_t sender_id __attribute__((unused)), uint32_t stamp __attribute__((unused)),
                   struct GpsState *gps_s)
{
  last_fix = *gps_s;
  slam_telemetry.fix_ms = get_sys_time_msec();
  slam_telemetry.nb_fix++;
}

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

static void send_slam_odom(struct transport_tx *trans, struct link_device *dev)
{
  float yaw = (float)slam_telemetry.yaw_gyro;
  float heading = stateGetNedToBodyEulers_f()->psi;
  pprz_msg_send_SLAM_ODOM(trans, dev, AC_ID,
                          &slam_telemetry.gyro_ms, &yaw, &slam_telemetry.gyro_r,
                          &heading, &slam_telemetry.nb_gyro);
}

#include "modules/datalink/telemetry_links.h"

/** nb_fix of the last SLAM_GPS sent, per link (radio, SD card, companion...) */
static uint32_t sent_fix[TELEMETRY_LINKS_MAX];
static void *sent_fix_devs[TELEMETRY_LINKS_MAX];

/** Sent only when there is a new fix since the last message on this link */
static void send_slam_gps(struct transport_tx *trans, struct link_device *dev)
{
  int8_t link = telemetry_link_slot(sent_fix_devs, TELEMETRY_LINKS_MAX, dev);
  if (link < 0 || slam_telemetry.nb_fix == sent_fix[link]) {
    return;
  }
  sent_fix[link] = slam_telemetry.nb_fix;
  int32_t hmsl = last_fix.hmsl;
  pprz_msg_send_SLAM_GPS(trans, dev, AC_ID,
                         &slam_telemetry.fix_ms, &last_fix.tow,
                         &last_fix.lla_pos.lat, &last_fix.lla_pos.lon, &hmsl,
                         &last_fix.gspeed, &last_fix.course,
                         &last_fix.hacc, &last_fix.sacc,
                         &last_fix.fix, &last_fix.num_sv, &slam_telemetry.nb_fix);
}

#if SITL
static void send_slam_truth(struct transport_tx *trans, struct link_device *dev)
{
  uint32_t now = get_sys_time_msec();
  float east = (float)fdm.ltpprz_pos.y;
  float north = (float)fdm.ltpprz_pos.x;
  float psi = (float)fdm.ltp_to_body_eulers.psi;
  pprz_msg_send_SLAM_TRUTH(trans, dev, AC_ID, &now, &east, &north, &psi);
}
#endif
#endif

void slam_telemetry_init(void)
{
  slam_telemetry.yaw_gyro = 0.;
  slam_telemetry.gyro_r = 0.f;
  slam_telemetry.nb_gyro = 0;
  slam_telemetry.nb_fix = 0;

  AbiBindMsgIMU_GYRO(SLAM_TELEMETRY_GYRO_ID, &gyro_ev, gyro_cb);
  AbiBindMsgGPS(SLAM_TELEMETRY_GPS_ID, &gps_ev, gps_cb);

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_SLAM_ODOM, send_slam_odom);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_SLAM_GPS, send_slam_gps);
#if SITL
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_SLAM_TRUTH, send_slam_truth);
#endif
#endif
}
