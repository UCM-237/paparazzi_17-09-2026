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

/** @file modules/lidar/rplidar.h
 *  @brief Driver for the Slamtec RPLIDAR C1 2D lidar (UART, standard scan).
 *
 *  Angles are in the rover body frame: 0 deg = front, clockwise seen from
 *  above (90 deg = right), like the heading. Distances are in mm, 0 = no
 *  return in that direction during the last revolution.
 *
 *  In NPS the lidar is simulated (rplidar_sim.c): the same parser receives
 *  the bytes a real C1 would send, computed from the obstacles of a world file.
 */

#ifndef RPLIDAR_H
#define RPLIDAR_H

#include "std.h"
#include "modules/lidar/rplidar_protocol.h"

/** Number of angular bins of a revolution (1 deg by default) */
#ifndef RPLIDAR_NB_BINS
#define RPLIDAR_NB_BINS 360
#endif

/** Number of sectors sent to the ground (min distance per sector) */
#ifndef RPLIDAR_NB_SECTORS
#define RPLIDAR_NB_SECTORS 36
#endif

/** Angle of the lidar 0 deg mark from the rover front, clockwise [deg] */
#ifndef RPLIDAR_MOUNT_ANGLE
#define RPLIDAR_MOUNT_ANGLE 0.f
#endif

/** TRUE if the lidar is mounted upside down (angles counter-clockwise) */
#ifndef RPLIDAR_MIRROR
#define RPLIDAR_MIRROR FALSE
#endif

/** Points closer than this are ignored (rover body, cables) [m] */
#ifndef RPLIDAR_MIN_RANGE
#define RPLIDAR_MIN_RANGE 0.05f
#endif

/** Send whole revolutions in RPLIDAR_SCAN messages (offline SLAM) */
#ifndef RPLIDAR_SEND_SCAN
#define RPLIDAR_SEND_SCAN FALSE
#endif

/** Bins per RPLIDAR_SCAN message (2 bytes each, a PPRZ frame is at most 255 bytes) */
#ifndef RPLIDAR_SCAN_CHUNK
#define RPLIDAR_SCAN_CHUNK 90
#endif

enum RplidarStatus {
  RPLIDAR_INIT,       ///< nothing sent yet
  RPLIDAR_STOPPING,   ///< STOP sent, waiting before SCAN
  RPLIDAR_WAIT_SCAN,  ///< SCAN sent, waiting for the descriptor
  RPLIDAR_SCANNING    ///< receiving measurements
};

/** One complete revolution */
struct RplidarScan {
  uint16_t bins[RPLIDAR_NB_BINS];       ///< min distance per bin [mm], bin i centred on i*360/NB_BINS deg
  uint16_t sectors[RPLIDAR_NB_SECTORS]; ///< min distance per sector [mm], sector i centred on i*360/NB_SECTORS deg
  uint16_t nb_points;                   ///< valid points (distance > 0)
};

struct Rplidar {
  struct link_device *device;
  enum RplidarStatus status;
  struct RplidarParser parser;
  struct RplidarScan scan;      ///< last complete revolution
  struct RplidarScan work;      ///< revolution being received
  bool have_start;              ///< a revolution start was seen since SCAN
  float scan_freq;              ///< measured revolution frequency [Hz]
  uint32_t nb_revs;             ///< complete revolutions received (increases at each new scan)
  uint16_t restarts;            ///< STOP/SCAN sequences sent after a timeout
  float status_time;            ///< time of the last status change [s]
  float last_node_time;         ///< time of the last valid node [s]
  bool got_node;                ///< a valid node was received since SCAN
  float last_rev_time;          ///< time of the last revolution start [s]
  uint32_t scan_stamp_ms;       ///< autopilot time at the end of the last revolution [ms]
  uint16_t scan_duration_ms;    ///< duration of the last revolution [ms]
};

extern struct Rplidar rplidar;

extern void rplidar_init(void);
extern void rplidar_periodic(void);
extern void rplidar_event(void);

/** Minimum distance [m] in the body-frame sector [from_deg, to_deg] (clockwise,
 *  may wrap through 0), from the last revolution. Returns -1 if no return.
 */
extern float rplidar_min_distance(float from_deg, float to_deg);

#endif /* RPLIDAR_H */
