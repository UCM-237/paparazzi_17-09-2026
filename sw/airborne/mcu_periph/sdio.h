/*
 * Copyright (C) 2015 Gautier Hattenberger, Alexandre Bustico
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
 *
 */

/** \file mcu_periph/sdio.h
 *  \brief arch independent SDIO API
 *
 */

#ifndef MCU_PERIPH_SDIO_H
#define MCU_PERIPH_SDIO_H

#if defined(HAL_USE_MMC_SPI) && HAL_USE_MMC_SPI
/* SD card wired to a SPI bus (ChibiOS MMC_SPI driver), see sdio_mmc_spi_arch.c */
#include <hal.h>
typedef MMCDriver SdioDriver;
/** The MMC driver instance (FatFS and USB mass storage use it) */
extern MMCDriver MMCD1;
#else
/* SD card wired to the SDIO/SDMMC peripheral (ChibiOS SDC driver) */
typedef struct SDCDriver SDCDriver;
typedef SDCDriver SdioDriver;
#endif

/** Connect a SD card on SDIO peripheral
 */
bool sdio_connect(SdioDriver *sdc);

/** Disconnect a SD card on SDIO peripheral
 */
bool sdio_disconnect(SdioDriver *sdc);

/** Check if a SD card is inserted
 */
bool is_card_inserted(SdioDriver *sdc);

#endif

