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
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/**
 * @file modules/loggers/logger_rover_csv.c
 *
 * Rover state to a CSV file on the SD card (ChibiOS).
 *
 * The file is created as  /ROVER/rov_NNNN.LOG  (CSV text) once the SD logger
 * (logger_sd_chibios) has mounted the card, and is closed with the other
 * log files on power loss or when the logger stops.
 *
 * How it works (the pattern to copy for your own log files):
 *  1. wait until the SD logger is running (pprzLogFile != -1)
 *  2. open a file once with sdLogOpenLog()
 *  3. write lines with sdLogWriteLog() (printf syntax). The call only
 *     queues the text: the SD thread does the slow card access, so this
 *     is safe to call from a periodic function of the main loop.
 */

#include "modules/loggers/logger_rover_csv.h"
#include "modules/loggers/sdlog_chibios.h"
#include "mcu_periph/sys_time.h"
#include "state.h"
#include "autopilot.h"
#include "modules/gps/gps.h"
#include "modules/energy/electrical.h"
#include "modules/core/commands.h"
#include "math/pprz_algebra.h"

/** directory and file prefix on the SD card (FAT 8.3 names) */
#ifndef LOGGER_ROVER_CSV_DIR
#define LOGGER_ROVER_CSV_DIR "ROVER"
#endif
#ifndef LOGGER_ROVER_CSV_PREFIX
#define LOGGER_ROVER_CSV_PREFIX "rov_"
#endif
/** data is written to the card at least every N seconds */
#ifndef LOGGER_ROVER_CSV_FLUSH_PERIOD
#define LOGGER_ROVER_CSV_FLUSH_PERIOD 2
#endif
/** try to keep the file in one contiguous area of N MB (faster writes) */
#ifndef LOGGER_ROVER_CSV_CONTIGUOUS_MB
#define LOGGER_ROVER_CSV_CONTIGUOUS_MB 10
#endif

bool logger_rover_csv_enabled = true;

static FileDes csv_file = -1;
static bool csv_failed = false;

static void write_header(void)
{
  sdLogWriteLog(csv_file, "time_s,ap_mode,gps_fix,gps_sv,x_m,y_m,speed_ms,psi_deg,vsupply_V");
#if COMMANDS_NB
  for (unsigned int i = 0; i < COMMANDS_NB; i++) {
    sdLogWriteLog(csv_file, ",cmd_%u", i);
  }
#endif
  sdLogWriteLog(csv_file, "\n");
}

void logger_rover_csv_periodic(void)
{
  // 1. the SD card is ready when the main pprzlog file is open
  if (pprzLogFile == -1 || csv_failed) {
    return;
  }

  // 2. open our own file once
  if (csv_file == -1) {
    char name[32];
    SdioError err = sdLogOpenLog(&csv_file, LOGGER_ROVER_CSV_DIR, LOGGER_ROVER_CSV_PREFIX,
                                 LOGGER_ROVER_CSV_FLUSH_PERIOD, LOG_APPEND_TAG_AT_CLOSE_DISABLED,
                                 LOGGER_ROVER_CSV_CONTIGUOUS_MB, LOG_PREALLOCATION_DISABLED,
                                 name, sizeof(name));
    // CANNOT_EXPAND only means no contiguous area was found: the file is open
    if (err != SDLOG_OK && err != SDLOG_CANNOT_EXPAND) {
      csv_failed = true;   // e.g. SDLOG_NUM_FILES too small: do not retry
      csv_file = -1;
      return;
    }
    write_header();
  }

  if (!logger_rover_csv_enabled) {
    return;
  }

  // 3. one line per call
  struct EnuCoor_f *pos = stateGetPositionEnu_f();
  sdLogWriteLog(csv_file, "%.3f,%u,%u,%u,%.2f,%.2f,%.2f,%.1f,%.2f",
                get_sys_time_float(),
                autopilot_get_mode(),
                gps.fix, gps.num_sv,
                pos->x, pos->y,
                stateGetHorizontalSpeedNorm_f(),
                DegOfRad(stateGetNedToBodyEulers_f()->psi),
                electrical.vsupply);
#if COMMANDS_NB
  for (unsigned int i = 0; i < COMMANDS_NB; i++) {
    sdLogWriteLog(csv_file, ",%d", commands[i]);
  }
#endif
  sdLogWriteLog(csv_file, "\n");
}
