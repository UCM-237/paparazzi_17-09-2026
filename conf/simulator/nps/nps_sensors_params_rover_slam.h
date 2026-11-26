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

/** @file nps_sensors_params_rover_slam.h
 *  NPS sensor errors for testing SLAM with the rovers: a standalone u-blox
 *  class GPS (white noise plus a slowly varying bias and latency) and a MEMS
 *  gyro with noise and a wandering bias. The default parameters have a GPS
 *  with 1 mm of noise and a perfect gyro, against which fusion cannot improve.
 */

#ifndef NPS_SENSORS_PARAMS_ROVER_SLAM_H
#define NPS_SENSORS_PARAMS_ROVER_SLAM_H

#include "nps_sensors_params_default.h"

/* gyro: white noise per sample (the bias random walk of the common file is kept) */
#undef NPS_GYRO_NOISE_STD_DEV_P
#undef NPS_GYRO_NOISE_STD_DEV_Q
#undef NPS_GYRO_NOISE_STD_DEV_R
#define NPS_GYRO_NOISE_STD_DEV_P  RadOfDeg(0.3)
#define NPS_GYRO_NOISE_STD_DEV_Q  RadOfDeg(0.3)
#define NPS_GYRO_NOISE_STD_DEV_R  RadOfDeg(0.3)
#undef NPS_GYRO_BIAS_INITIAL_R
#define NPS_GYRO_BIAS_INITIAL_R   RadOfDeg(0.2)

/* GPS: metres, m/s, s */
#undef NPS_GPS_SPEED_NOISE_STD_DEV
#undef NPS_GPS_SPEED_LATENCY
#undef NPS_GPS_POS_NOISE_STD_DEV
#undef NPS_GPS_POS_BIAS_RANDOM_WALK_STD_DEV_X
#undef NPS_GPS_POS_BIAS_RANDOM_WALK_STD_DEV_Y
#undef NPS_GPS_POS_BIAS_RANDOM_WALK_STD_DEV_Z
#undef NPS_GPS_POS_LATENCY
#define NPS_GPS_SPEED_NOISE_STD_DEV            0.1
#define NPS_GPS_SPEED_LATENCY                  0.1
#define NPS_GPS_POS_NOISE_STD_DEV              0.3
#define NPS_GPS_POS_BIAS_RANDOM_WALK_STD_DEV_X 0.3
#define NPS_GPS_POS_BIAS_RANDOM_WALK_STD_DEV_Y 0.3
#define NPS_GPS_POS_BIAS_RANDOM_WALK_STD_DEV_Z 0.3
#define NPS_GPS_POS_LATENCY                    0.1

#endif
