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

/** @file modules/lidar/rplidar.c
 *  @brief Driver for the Slamtec RPLIDAR C1 2D lidar (UART, standard scan).
 *
 *  Start sequence: STOP, wait 100 ms, SCAN, wait for the descriptor.
 *  If the descriptor does not arrive within 1 s, or no valid point arrives
 *  for 0.5 s while scanning (cable unplugged, lidar reset), the sequence is
 *  sent again.
 */

#include "modules/lidar/rplidar.h"
#include "mcu_periph/sys_time.h"
#include <string.h>

#if SITL
#include "modules/lidar/rplidar_sim.h"
#else
#include "mcu_periph/uart.h"
#endif

#define RPLIDAR_STOP_WAIT     0.1f   // s between STOP and SCAN
#define RPLIDAR_SCAN_TIMEOUT  1.0f   // s to receive the SCAN descriptor
#define RPLIDAR_DATA_TIMEOUT  0.5f   // s without valid points while scanning
/* The C1 answers SCAN with the descriptor at once, but sends the first points
 * only when its motor is up to speed (about 1 s). With only DATA_TIMEOUT for
 * the first point, the driver restarted before that: the motor started and
 * stopped in a loop and no point ever arrived. */
#ifndef RPLIDAR_SPINUP_TIMEOUT
#define RPLIDAR_SPINUP_TIMEOUT 3.0f  // s to receive the first point after the descriptor
#endif

struct Rplidar rplidar;

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

static void rplidar_send_telemetry(struct transport_tx *trans, struct link_device *dev)
{
  uint8_t status = (uint8_t)rplidar.status;
  uint32_t sync_errors = rplidar.parser.sync_errors;
  pprz_msg_send_RPLIDAR(trans, dev, AC_ID,
                        &status,
                        &rplidar.scan_freq,
                        &rplidar.scan.nb_points,
                        &rplidar.nb_revs,
                        &sync_errors,
                        &rplidar.restarts,
                        RPLIDAR_NB_SECTORS, rplidar.scan.sectors);
}

#if RPLIDAR_SEND_SCAN
#include "modules/datalink/telemetry_links.h"

/** Whole revolution being sent, one chunk per call so that the radio link
 *  gets a steady load: with a telemetry period T, one scan every
 *  T * nb_chunks seconds. One per link (radio, SD card, companion
 *  computer...), so that each gets whole scans at its own rate. */
struct RplidarScanTx {
  uint16_t bins[RPLIDAR_NB_BINS];
  uint32_t stamp;
  uint16_t duration;
  uint16_t scan_id;
  uint32_t rev;       ///< nb_revs of the scan being sent
  uint8_t chunk;      ///< next chunk to send
  bool busy;
};
#if USE_CHIBIOS_RTOS
/* about 2 kB used only by the CPU: in the core-coupled RAM of the F4 (CCM), the main SRAM is full */
#include "mcu_periph/ram_arch.h"
static IN_FAST_SECTION_CLEAR(struct RplidarScanTx scan_txs[TELEMETRY_LINKS_MAX]);
#else
static struct RplidarScanTx scan_txs[TELEMETRY_LINKS_MAX];
#endif
static void *scan_tx_devs[TELEMETRY_LINKS_MAX];

#define RPLIDAR_NB_CHUNKS ((RPLIDAR_NB_BINS + RPLIDAR_SCAN_CHUNK - 1) / RPLIDAR_SCAN_CHUNK)

static void rplidar_send_scan(struct transport_tx *trans, struct link_device *dev)
{
  int8_t link = telemetry_link_slot(scan_tx_devs, TELEMETRY_LINKS_MAX, dev);
  if (link < 0) {
    return;   // more links than TELEMETRY_LINKS_MAX
  }
  struct RplidarScanTx *tx = &scan_txs[link];
  if (!tx->busy) {
    if (rplidar.status != RPLIDAR_SCANNING || rplidar.nb_revs == 0 || rplidar.nb_revs == tx->rev) {
      return;   // no new revolution
    }
    memcpy(tx->bins, rplidar.scan.bins, sizeof(tx->bins));
    tx->stamp = rplidar.scan_stamp_ms;
    tx->duration = rplidar.scan_duration_ms;
    tx->rev = rplidar.nb_revs;
    tx->scan_id++;
    tx->chunk = 0;
    tx->busy = true;
  }
  uint8_t nb_chunks = RPLIDAR_NB_CHUNKS;
  uint16_t first = tx->chunk * RPLIDAR_SCAN_CHUNK;
  uint16_t nb_bins = RPLIDAR_NB_BINS;
  uint8_t n = (uint8_t)Min(RPLIDAR_SCAN_CHUNK, RPLIDAR_NB_BINS - first);
  pprz_msg_send_RPLIDAR_SCAN(trans, dev, AC_ID, &tx->scan_id, &tx->stamp, &tx->duration,
                             &tx->chunk, &nb_chunks, &first, &nb_bins, n, &tx->bins[first]);
  tx->chunk++;
  if (tx->chunk >= nb_chunks) {
    tx->busy = false;
  }
}
#endif
#endif

static void send_cmd(uint8_t cmd)
{
#if SITL
  rplidar_sim_command(cmd);
#else
  uint8_t buf[2];
  uint8_t n = rplidar_build_request(cmd, buf);
  for (uint8_t i = 0; i < n; i++) {
    rplidar.device->put_byte(rplidar.device->periph, 0, buf[i]);
  }
#endif
}

static void set_status(enum RplidarStatus status)
{
  rplidar.status = status;
  rplidar.status_time = get_sys_time_float();
}

static float wrap_360(float a)
{
  while (a >= 360.f) { a -= 360.f; }
  while (a < 0.f) { a += 360.f; }
  return a;
}

/** Lidar angle [1/64 deg] to body angle [deg] in [0, 360) */
static float body_angle(uint16_t angle_q6)
{
  float a = angle_q6 / 64.f;
  if (RPLIDAR_MIRROR) {
    a = -a;
  }
  return wrap_360(a + RPLIDAR_MOUNT_ANGLE);
}

/** Index of the bin/sector centred on i*360/n that contains angle a [deg] */
static uint16_t angle_index(float a, uint16_t n)
{
  uint16_t i = (uint16_t)(a * n / 360.f + 0.5f);
  return i % n;
}

static void clear_scan(struct RplidarScan *s)
{
  memset(s, 0, sizeof(*s));
}

/** Keep the smallest non-zero distance (0 = no return) */
static inline void keep_min_nonzero(uint16_t *v, uint16_t d)
{
  if (d != 0 && (*v == 0 || d < *v)) {
    *v = d;
  }
}

static void handle_node(const struct RplidarNode *node)
{
  float now = get_sys_time_float();
  rplidar.last_node_time = now;
  rplidar.got_node = true;

  if (node->start) {
    if (rplidar.have_start) {
      // Revolution complete
      rplidar.scan = rplidar.work;
      rplidar.nb_revs++;
      float dt = now - rplidar.last_rev_time;
      rplidar.scan_stamp_ms = get_sys_time_msec();
      rplidar.scan_duration_ms = (uint16_t)(dt * 1000.f + 0.5f);
      if (dt > 0.f) {
        float f = 1.f / dt;
        rplidar.scan_freq = (rplidar.scan_freq == 0.f) ? f : 0.8f * rplidar.scan_freq + 0.2f * f;
      }
    }
    clear_scan(&rplidar.work);
    rplidar.have_start = true;
    rplidar.last_rev_time = now;
  }
  if (!rplidar.have_start) {
    return; // partial revolution before the first start flag
  }

  uint16_t d_mm = node->distance_q2 / 4;
  if (d_mm == 0 || d_mm < (uint16_t)(RPLIDAR_MIN_RANGE * 1000.f)) {
    return;
  }
  float a = body_angle(node->angle_q6);
  keep_min_nonzero(&rplidar.work.bins[angle_index(a, RPLIDAR_NB_BINS)], d_mm);
  keep_min_nonzero(&rplidar.work.sectors[angle_index(a, RPLIDAR_NB_SECTORS)], d_mm);
  rplidar.work.nb_points++;
}

static void handle_byte(uint8_t byte)
{
  struct RplidarNode node;
  bool got = rplidar_parse_byte(&rplidar.parser, byte, &node);
  if (rplidar.status == RPLIDAR_WAIT_SCAN && rplidar.parser.state == RPLIDAR_PARSE_NODES) {
    set_status(RPLIDAR_SCANNING);
    rplidar.last_node_time = get_sys_time_float();
  }
  if (got && rplidar.status == RPLIDAR_SCANNING) {
    handle_node(&node);
  }
}

void rplidar_init(void)
{
  memset(&rplidar, 0, sizeof(rplidar));
#if SITL
  rplidar_sim_init();
#else
  rplidar.device = &((RPLIDAR_PORT).device);
#endif
  rplidar_parser_reset(&rplidar.parser);
  set_status(RPLIDAR_INIT);

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_RPLIDAR, rplidar_send_telemetry);
#if RPLIDAR_SEND_SCAN
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_RPLIDAR_SCAN, rplidar_send_scan);
#endif
#endif
}

/** Start sequence and timeouts, called at about 10 Hz */
void rplidar_periodic(void)
{
  float now = get_sys_time_float();
  float dt = now - rplidar.status_time;

  switch (rplidar.status) {
    case RPLIDAR_INIT:
      send_cmd(RPLIDAR_CMD_STOP);
      set_status(RPLIDAR_STOPPING);
      break;
    case RPLIDAR_STOPPING:
      if (dt >= RPLIDAR_STOP_WAIT) {
        rplidar_parser_reset(&rplidar.parser);
        rplidar.have_start = false;
        rplidar.got_node = false;
        send_cmd(RPLIDAR_CMD_SCAN);
        set_status(RPLIDAR_WAIT_SCAN);
      }
      break;
    case RPLIDAR_WAIT_SCAN:
      if (dt > RPLIDAR_SCAN_TIMEOUT) {
        rplidar.restarts++;
        set_status(RPLIDAR_INIT);
      }
      break;
    case RPLIDAR_SCANNING:
      if (now - rplidar.last_node_time >
          (rplidar.got_node ? RPLIDAR_DATA_TIMEOUT : RPLIDAR_SPINUP_TIMEOUT)) {
        rplidar.restarts++;
        rplidar.scan_freq = 0.f;
        clear_scan(&rplidar.scan);
        set_status(RPLIDAR_INIT);
      }
      break;
    default:
      set_status(RPLIDAR_INIT);
      break;
  }
}

void rplidar_event(void)
{
#if SITL
  uint8_t buf[256];
  uint16_t n;
  while ((n = rplidar_sim_read(buf, sizeof(buf))) > 0) {
    for (uint16_t i = 0; i < n; i++) {
      handle_byte(buf[i]);
    }
  }
#else
  while (rplidar.device->char_available(rplidar.device->periph)) {
    handle_byte(rplidar.device->get_byte(rplidar.device->periph));
  }
#endif
}

float rplidar_min_distance(float from_deg, float to_deg)
{
  uint16_t i = angle_index(wrap_360(from_deg), RPLIDAR_NB_BINS);
  uint16_t last = angle_index(wrap_360(to_deg), RPLIDAR_NB_BINS);
  uint16_t best = 0;
  for (uint16_t k = 0; k < RPLIDAR_NB_BINS; k++) {
    keep_min_nonzero(&best, rplidar.scan.bins[i]);
    if (i == last) {
      break;
    }
    i = (i + 1) % RPLIDAR_NB_BINS;
  }
  return best ? best / 1000.f : -1.f;
}
