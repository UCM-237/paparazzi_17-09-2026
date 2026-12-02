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

/** @file modules/debug/uart_heartbeat.c
 *  @brief Plain text line on a UART at a fixed period (see uart_heartbeat.h).
 */

#include "modules/debug/uart_heartbeat.h"
#include "mcu_periph/uart.h"
#include "mcu_periph/sys_time.h"
#include "generated/airframe.h"
#include "autopilot.h"
#include "modules/gps/gps.h"

static uint32_t count = 0;

/** Append a NUL-terminated string, return the new length */
static uint8_t put_str(char *buf, uint8_t len, uint8_t size, const char *s)
{
  while (*s && len < size) { buf[len++] = *s++; }
  return len;
}

/** Append an unsigned integer in decimal, return the new length */
static uint8_t put_uint(char *buf, uint8_t len, uint8_t size, uint32_t v)
{
  char digits[10];
  uint8_t n = 0;
  do { digits[n++] = (char)('0' + v % 10); v /= 10; } while (v > 0 && n < sizeof(digits));
  while (n > 0 && len < size) { buf[len++] = digits[--n]; }
  return len;
}

/** Queue a line on the heartbeat UART, dropped rather than blocking */
static void send_line(const char *buf, uint8_t len)
{
  struct uart_periph *p = &(UART_HEARTBEAT_PORT);
  long fd = 0;
  if (uart_check_free_space(p, &fd, len)) {
    uart_put_buffer(p, fd, (const uint8_t *)buf, len);
    uart_send_message(p, fd);
  }
}

void uart_heartbeat_init(void)
{
  // one line at init: if it shows up but the periodic lines don't,
  // the UART works and the main loop stops after the init
  char buf[32];
  uint8_t len = 0;
  count = 0;
  len = put_str(buf, len, sizeof(buf), "pprz ac=");
  len = put_uint(buf, len, sizeof(buf), AC_ID);
  len = put_str(buf, len, sizeof(buf), " boot\r\n");
  send_line(buf, len);
}

void uart_heartbeat_periodic(void)
{
  char buf[96];
  const uint8_t size = sizeof(buf);
  uint8_t len = 0;
  count++;
  len = put_str(buf, len, size, "pprz ac=");
  len = put_uint(buf, len, size, AC_ID);
  len = put_str(buf, len, size, " alive n=");
  len = put_uint(buf, len, size, count);
  len = put_str(buf, len, size, " t=");
  len = put_uint(buf, len, size, get_sys_time_msec() / 1000);
  len = put_str(buf, len, size, " mode=");
  len = put_uint(buf, len, size, autopilot_get_mode());
  len = put_str(buf, len, size, " gps=");
  len = put_uint(buf, len, size, gps.fix);
  len = put_str(buf, len, size, " sv=");
  len = put_uint(buf, len, size, gps.num_sv);
  len = put_str(buf, len, size, "\r\n");

  send_line(buf, len);
}
