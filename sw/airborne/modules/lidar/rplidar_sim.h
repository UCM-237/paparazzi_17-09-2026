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

/** @file modules/lidar/rplidar_sim.h
 *  @brief Simulated RPLIDAR C1 for NPS.
 *
 *  Behaves like the device on its UART: answers STOP and SCAN, and while
 *  scanning produces the descriptor and the 5-byte nodes, at the C1 sample
 *  rate, with the distances to the obstacles of a world file seen from the
 *  simulated rover pose.
 *
 *  World file (XML), coordinates in metres, ENU from the flight plan origin
 *  (lat0, lon0): x = east, y = north.
 *
 *    <rplidar_world>
 *      <circle x="3" y="-5" r="0.4"/>
 *      <segment x1="-10" y1="5" x2="10" y2="5"/>
 *      <polygon>                     <!-- closed; closed="false" for a polyline -->
 *        <point x="0" y="0"/> <point x="1" y="0"/> <point x="1" y="1"/>
 *      </polygon>
 *    </rplidar_world>
 *
 *  The file is RPLIDAR_SIM_WORLD (relative to $PAPARAZZI_HOME unless absolute),
 *  or the environment variable RPLIDAR_SIM_WORLD if set. It is read again
 *  while the simulation runs whenever it changes on disk.
 */

#ifndef RPLIDAR_SIM_H
#define RPLIDAR_SIM_H

#include <stdint.h>

extern void rplidar_sim_init(void);
/** A request sent to the lidar */
extern void rplidar_sim_command(uint8_t cmd);
/** Bytes sent by the lidar since the last call. @return number of bytes */
extern uint16_t rplidar_sim_read(uint8_t *buf, uint16_t max);

#endif /* RPLIDAR_SIM_H */
