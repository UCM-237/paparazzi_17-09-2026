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

/** @file modules/slam/slam_telemetry.h
 *  @brief Telemetry of the raw sensors for offline SLAM.
 *
 *  SLAM_ODOM: integral of the body z gyro (yaw change between any two instants
 *             is a difference, robust to lost messages) and the state heading.
 *  SLAM_GPS:  every new GPS fix, raw.
 *  SLAM_TRUTH (NPS only): the true pose.
 *  All with the autopilot time, the same clock as RPLIDAR_SCAN, so the ground
 *  can align them whatever the latency of the radio link.
 */

#ifndef SLAM_TELEMETRY_H
#define SLAM_TELEMETRY_H

#include "std.h"

struct SlamTelemetry {
  double yaw_gyro;          ///< integral of the body z rate [rad], clockwise
  float gyro_r;             ///< last body z rate [rad/s]
  uint32_t gyro_stamp_us;   ///< ABI stamp of the last gyro sample
  uint32_t gyro_ms;         ///< autopilot time of the last gyro sample [ms]
  uint32_t nb_gyro;
  uint32_t nb_fix;          ///< GPS fixes received
  uint32_t fix_ms;          ///< autopilot time of the last fix [ms]
  uint32_t sent_fix;        ///< nb_fix of the last SLAM_GPS sent
};

extern struct SlamTelemetry slam_telemetry;

extern void slam_telemetry_init(void);

#endif /* SLAM_TELEMETRY_H */
