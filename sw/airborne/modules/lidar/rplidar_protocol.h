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

/** @file modules/lidar/rplidar_protocol.h
 *  @brief Slamtec RPLIDAR serial protocol (standard SCAN mode).
 *
 *  Plain C, no Paparazzi dependencies, so it can be unit tested on the PC
 *  (tests/lidar) and shared by the driver and the NPS simulated lidar.
 *
 *  Request:  0xA5 <cmd>                      (commands without payload)
 *  Answer to SCAN: descriptor A5 5A 05 00 00 40 81, then 5-byte nodes:
 *    byte 0: quality[7:2] | !S (bit 1) | S (bit 0)   S = first point of a revolution
 *    byte 1: angle_q6[6:0] << 1 | C (bit 0, always 1)
 *    byte 2: angle_q6[14:7]
 *    byte 3-4: distance_q2 (little endian)
 *  angle [deg] = angle_q6 / 64, clockwise seen from above
 *  distance [mm] = distance_q2 / 4, 0 = no return
 */

#ifndef RPLIDAR_PROTOCOL_H
#define RPLIDAR_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#define RPLIDAR_SYNC1            0xA5
#define RPLIDAR_SYNC2            0x5A

#define RPLIDAR_CMD_STOP         0x25
#define RPLIDAR_CMD_RESET        0x40
#define RPLIDAR_CMD_SCAN         0x20
#define RPLIDAR_CMD_GET_HEALTH   0x52

#define RPLIDAR_DESCRIPTOR_LEN   7
#define RPLIDAR_NODE_LEN         5

/** Descriptor sent by the lidar in answer to SCAN */
extern const uint8_t rplidar_scan_descriptor[RPLIDAR_DESCRIPTOR_LEN];

/** One measurement */
struct RplidarNode {
  uint16_t angle_q6;     ///< angle in 1/64 deg, [0, 360*64)
  uint16_t distance_q2;  ///< distance in 1/4 mm, 0 = no return
  uint8_t quality;       ///< 0..63
  bool start;            ///< first point of a new revolution
};

enum RplidarParseState {
  RPLIDAR_PARSE_DESCRIPTOR,  ///< waiting for the SCAN descriptor
  RPLIDAR_PARSE_NODES        ///< receiving measurement nodes
};

struct RplidarParser {
  enum RplidarParseState state;
  uint8_t buf[RPLIDAR_DESCRIPTOR_LEN];
  uint8_t idx;
  uint32_t sync_errors;      ///< bytes dropped to resynchronise
};

/** Reset the parser, waiting for a new descriptor */
extern void rplidar_parser_reset(struct RplidarParser *p);

/** Parse one byte.
 *  @return true when a complete valid node was decoded into *node
 */
extern bool rplidar_parse_byte(struct RplidarParser *p, uint8_t byte, struct RplidarNode *node);

/** Encode a node in its 5-byte wire format (used by the simulator and tests) */
extern void rplidar_encode_node(const struct RplidarNode *node, uint8_t out[RPLIDAR_NODE_LEN]);

/** Build a request without payload. @return number of bytes written (2) */
extern uint8_t rplidar_build_request(uint8_t cmd, uint8_t out[2]);

#endif /* RPLIDAR_PROTOCOL_H */
