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

/** @file modules/lidar/rplidar_protocol.c
 *  @brief Slamtec RPLIDAR serial protocol (standard SCAN mode).
 */

#include "rplidar_protocol.h"
#include <string.h>

const uint8_t rplidar_scan_descriptor[RPLIDAR_DESCRIPTOR_LEN] = {
  RPLIDAR_SYNC1, RPLIDAR_SYNC2, 0x05, 0x00, 0x00, 0x40, 0x81
};

void rplidar_parser_reset(struct RplidarParser *p)
{
  p->state = RPLIDAR_PARSE_DESCRIPTOR;
  p->idx = 0;
}

/** Check the redundant bits of a node and that the angle is in range */
static bool node_valid(const uint8_t *b)
{
  bool s = b[0] & 0x01;
  bool not_s = (b[0] >> 1) & 0x01;
  bool c = b[1] & 0x01;
  uint16_t angle_q6 = (uint16_t)((b[1] >> 1) | ((uint16_t)b[2] << 7));
  return (s != not_s) && c && angle_q6 < 360 * 64;
}

static void decode_node(const uint8_t *b, struct RplidarNode *node)
{
  node->start = b[0] & 0x01;
  node->quality = b[0] >> 2;
  node->angle_q6 = (uint16_t)((b[1] >> 1) | ((uint16_t)b[2] << 7));
  node->distance_q2 = (uint16_t)(b[3] | ((uint16_t)b[4] << 8));
}

/** Drop the first byte of the buffer (resynchronisation) */
static void shift_one(struct RplidarParser *p)
{
  memmove(p->buf, p->buf + 1, p->idx - 1);
  p->idx--;
  p->sync_errors++;
}

bool rplidar_parse_byte(struct RplidarParser *p, uint8_t byte, struct RplidarNode *node)
{
  switch (p->state) {
    case RPLIDAR_PARSE_DESCRIPTOR:
      // Match the descriptor byte by byte, restart on mismatch
      if (byte == rplidar_scan_descriptor[p->idx]) {
        p->idx++;
        if (p->idx == RPLIDAR_DESCRIPTOR_LEN) {
          p->state = RPLIDAR_PARSE_NODES;
          p->idx = 0;
        }
      } else {
        p->idx = (byte == rplidar_scan_descriptor[0]) ? 1 : 0;
      }
      return false;

    case RPLIDAR_PARSE_NODES:
      p->buf[p->idx++] = byte;
      // Byte 0 alone can already be rejected (S and !S equal)
      while (p->idx > 0) {
        if (p->idx >= 1 && (((p->buf[0] & 0x01) ^ ((p->buf[0] >> 1) & 0x01)) == 0)) {
          shift_one(p);
          continue;
        }
        if (p->idx >= 2 && !(p->buf[1] & 0x01)) {
          shift_one(p);
          continue;
        }
        break;
      }
      if (p->idx < RPLIDAR_NODE_LEN) {
        return false;
      }
      if (!node_valid(p->buf)) {
        shift_one(p);
        return false;
      }
      decode_node(p->buf, node);
      p->idx = 0;
      return true;

    default:
      rplidar_parser_reset(p);
      return false;
  }
}

void rplidar_encode_node(const struct RplidarNode *node, uint8_t out[RPLIDAR_NODE_LEN])
{
  uint8_t s = node->start ? 1 : 0;
  out[0] = (uint8_t)(((node->quality & 0x3F) << 2) | ((!s) << 1) | s);
  out[1] = (uint8_t)(((node->angle_q6 & 0x7F) << 1) | 0x01);
  out[2] = (uint8_t)(node->angle_q6 >> 7);
  out[3] = (uint8_t)(node->distance_q2 & 0xFF);
  out[4] = (uint8_t)(node->distance_q2 >> 8);
}

uint8_t rplidar_build_request(uint8_t cmd, uint8_t out[2])
{
  out[0] = RPLIDAR_SYNC1;
  out[1] = cmd;
  return 2;
}
