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

/** @file modules/slam/slam_icp.h
 *  @brief Lidar odometry on board: ICP between consecutive keyframes of the RPLIDAR.
 *
 *  At each new revolution of lidar_rplidar, the dead reckoning since the last
 *  keyframe (yaw from the integrated gyro of slam_telemetry, distance from the
 *  GPS ground speed, constant curvature arc) decides whether it is a new
 *  keyframe, as the offline SLAM (pprz-rover-slam, graphslam_gnss): translation
 *  of at least SLAM_ICP_MIN_TRANSLATION or rotation of at least
 *  SLAM_ICP_MIN_ROTATION. Each new keyframe is matched against the previous one
 *  with the point-to-line ICP of icp2d.h, starting from the dead reckoning, and
 *  the result goes out in a SLAM_ICP message with its quality measures, accepted
 *  or not: the companion computer that builds the pose graph decides.
 *
 *  The ICP advances by small steps, one per event call (SLAM_ICP_STEP_POINTS
 *  points of a pass), so that the main loop is never blocked for long: it works
 *  on bare metal boards as on ChibiOS, and the same in NPS. If a keyframe is
 *  due while the previous ICP is still running, it waits for the next
 *  revolution (nb_busy).
 *
 *  Frames: poses are in the body frame of the previous keyframe, x forward,
 *  y left, theta counter-clockwise (ROS convention, as the offline SLAM).
 */

#ifndef SLAM_ICP_H
#define SLAM_ICP_H

#include "std.h"

enum SlamIcpStatus {
  SLAM_ICP_OK = 0,        ///< matched (quality measures to be checked by the user)
  SLAM_ICP_NO_MATCH = 1,  ///< not enough correspondences
  SLAM_ICP_FIRST = 2      ///< first keyframe, nothing to match
};

/** Result of one keyframe */
struct SlamIcpResult {
  uint16_t kf_id;             ///< keyframe number, the previous one is kf_id - 1
  uint32_t stamp_ms;          ///< end of the revolution (as RPLIDAR_SCAN.stamp) [ms]
  uint32_t stamp_prev_ms;     ///< same for the previous keyframe [ms]
  uint16_t duration_ms;       ///< duration of the revolution [ms]
  uint16_t duration_prev_ms;
  float x, y, theta;          ///< ICP: pose of this keyframe in the previous one [m, m, rad]
  float guess_x, guess_y, guess_theta; ///< dead reckoning, initial guess of the ICP
  float inlier_ratio;
  float rmse;                 ///< [m]
  float conditioning;
  uint8_t iterations;
  uint16_t nb_points;         ///< points of this keyframe after the voxel filter
  uint8_t status;             ///< enum SlamIcpStatus
  uint32_t cpu_us;            ///< time spent in the steps of the job (scan, match, index) [us]
  uint32_t latency_us;        ///< from the start of the job to its result [us]
  uint16_t max_step_us;       ///< longest step: longest time taken from the main loop at once [us]
};

struct SlamIcp {
  uint16_t nb_keyframes;
  uint16_t nb_busy;           ///< keyframes delayed because the ICP was busy
  uint16_t nb_sparse;         ///< revolutions skipped with fewer than SLAM_ICP_MIN_POINTS returns
  uint32_t max_cpu_us;        ///< largest cpu_us of a job
  uint16_t max_step_us;       ///< longest step of all jobs
  struct SlamIcpResult last;  ///< last result
};

extern struct SlamIcp slam_icp;

extern void slam_icp_init(void);
extern void slam_icp_event(void);

#endif /* SLAM_ICP_H */
