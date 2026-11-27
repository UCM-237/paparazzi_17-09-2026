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
 * @file modules/loggers/logger_rover_csv.h
 *
 * Rover state to a CSV file on the SD card (ChibiOS).
 * Also a template for writing your own log files: see doc/CHIBIOS_ROVERS.md.
 */

#ifndef LOGGER_ROVER_CSV_H
#define LOGGER_ROVER_CSV_H

#include "std.h"

/** lines per second */
#ifndef LOGGER_ROVER_CSV_FREQ
#define LOGGER_ROVER_CSV_FREQ 10
#endif

/** set to false from the GCS to pause logging, true to resume */
extern bool logger_rover_csv_enabled;

extern void logger_rover_csv_periodic(void);

#endif /* LOGGER_ROVER_CSV_H */
