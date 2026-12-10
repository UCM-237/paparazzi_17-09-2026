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

/** @file modules/datalink/telemetry_links.h
 *  @brief Per-link state for periodic telemetry senders.
 *
 *  A sender registered with register_periodic_telemetry is called by every
 *  telemetry process that lists its message (radio, SD card flight recorder,
 *  extra datalink to a companion computer...), each with its own device. A
 *  sender that keeps state between calls (the next chunk of a scan, the last
 *  GPS fix sent, a queue of results) must keep it per link, or the links
 *  share it: each would get only part of the data.
 *
 *  telemetry_link_slot gives each device its own index into the sender's
 *  state arrays, claimed the first time the device calls.
 */

#ifndef TELEMETRY_LINKS_H
#define TELEMETRY_LINKS_H

#include <stdint.h>

/** Links a stateful sender serves at most (radio, SD card, companion...) */
#ifndef TELEMETRY_LINKS_MAX
#define TELEMETRY_LINKS_MAX 3
#endif

/** Index of `dev` in `devs` (n entries, NULL = free), claiming a free entry the first time.
 *  @return the index, or -1 when all entries belong to other devices */
static inline int8_t telemetry_link_slot(void *devs[], uint8_t n, void *dev)
{
  for (uint8_t i = 0; i < n; i++) {
    if (devs[i] == dev) {
      return (int8_t)i;
    }
  }
  for (uint8_t i = 0; i < n; i++) {
    if (devs[i] == 0) {
      devs[i] = dev;
      return (int8_t)i;
    }
  }
  return -1;
}

#endif /* TELEMETRY_LINKS_H */
