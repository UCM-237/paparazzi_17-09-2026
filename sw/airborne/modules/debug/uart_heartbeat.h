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

/** @file modules/debug/uart_heartbeat.h
 *  @brief Plain text line on a UART at a fixed period, to see that the firmware runs.
 *
 *  Each line: "pprz ac=<AC_ID> alive n=<count> t=<uptime s> mode=<autopilot mode>
 *  gps=<fix> sv=<satellites>", ended by CR LF, readable with any serial terminal
 *  (screen, minicom, picocom) and a USB-serial adapter on the UART pins.
 */

#ifndef UART_HEARTBEAT_H
#define UART_HEARTBEAT_H

#include "std.h"

extern void uart_heartbeat_init(void);
extern void uart_heartbeat_periodic(void);

#endif /* UART_HEARTBEAT_H */
