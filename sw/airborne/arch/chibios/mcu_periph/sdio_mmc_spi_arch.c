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
 * @file arch/chibios/mcu_periph/sdio_mmc_spi_arch.c
 *
 * SD card on a SPI bus, using the ChibiOS MMC_SPI driver.
 *
 * Same API as sdio_arch.c (mcu_periph/sdio.h), so that the SD logger
 * (modules/loggers/sdlog_chibios) and the USB mass storage work unchanged
 * on boards whose SD slot is wired to SPI instead of SDIO
 * (Matek F405-WING, many small F4 flight controllers).
 *
 * The board file must define:
 *   SDLOG_MMC_SPI_DRIVER   SPI driver, e.g. SPID3
 *   SDLOG_MMC_SPI_CS_PORT  chip select port
 *   SDLOG_MMC_SPI_CS_PIN   chip select pad
 * and may define:
 *   SDLOG_MMC_SPI_LS_BR    SPI_CR1 baudrate bits during card init (<= 400 kHz)
 *   SDLOG_MMC_SPI_HS_BR    SPI_CR1 baudrate bits for data transfers
 *
 * The SPI bus must be dedicated to the SD card: the Paparazzi SPI driver
 * must not use it (no USE_SPIx for this bus in the airframe).
 */

#include "std.h"
#include <ch.h>
#include <hal.h>
#include "mcu_periph/sdio.h"
#include BOARD_CONFIG

#if !(defined(HAL_USE_MMC_SPI) && HAL_USE_MMC_SPI)
#error "sdio_mmc_spi_arch.c needs HAL_USE_MMC_SPI"
#endif

#ifndef SDLOG_MMC_SPI_DRIVER
#error "board file must define SDLOG_MMC_SPI_DRIVER (SPI bus of the SD card)"
#endif

/* default: /256 during init, /4 for transfers */
#ifndef SDLOG_MMC_SPI_LS_BR
#define SDLOG_MMC_SPI_LS_BR (SPI_CR1_BR_2 | SPI_CR1_BR_1 | SPI_CR1_BR_0)
#endif
#ifndef SDLOG_MMC_SPI_HS_BR
#define SDLOG_MMC_SPI_HS_BR (SPI_CR1_BR_0)
#endif

/* The MMC driver object. ChibiOS does not instantiate it: FatFS
 * (FATFS_HAL_DEVICE) and the USB mass storage refer to this one. */
MMCDriver MMCD1;

/* Small work buffer required by the MMC_SPI driver (non-cacheable on F7/H7:
 * this backend is meant for F4 boards, which have no data cache) */
static uint8_t mmc_buffer[MMC_BUFFER_SIZE] __attribute__((aligned(4)));

/* SPI mode 0, 8 bits, MSB first. Same initializer layout as spi_arch.c */
static const SPIConfig mmc_ls_cfg = {
  false,                       // no circular buffer
#if defined(HAL_LLD_SELECT_SPI_V2)
  false,                       // master
  NULL,                        // no data callback
#endif
  NULL,                        // no end/error callback
  SDLOG_MMC_SPI_CS_PORT,
  SDLOG_MMC_SPI_CS_PIN,
  SDLOG_MMC_SPI_LS_BR,
  0
};

static const SPIConfig mmc_hs_cfg = {
  false,
#if defined(HAL_LLD_SELECT_SPI_V2)
  false,
  NULL,
#endif
  NULL,
  SDLOG_MMC_SPI_CS_PORT,
  SDLOG_MMC_SPI_CS_PIN,
  SDLOG_MMC_SPI_HS_BR,
  0
};

static const MMCConfig mmc_cfg = {
  &SDLOG_MMC_SPI_DRIVER,
  &mmc_ls_cfg,
  &mmc_hs_cfg
};

static enum {STOP, CONNECT} cnxState = STOP;
static bool mmc_object_ready = false;

bool sdio_connect(SdioDriver *mmcp)
{
  if (!mmc_object_ready) {
    mmcObjectInit(mmcp, mmc_buffer);
    mmc_object_ready = true;
  }

  if (!mmcIsCardInserted(mmcp)) {
    return false;
  }

  if (cnxState == CONNECT) {
    return true;
  }

  // Try only 3 times to prevent hanging
  for (uint8_t i = 0; i < 3; i++) {
    mmcStart(mmcp, &mmc_cfg);
    if (mmcConnect(mmcp) == HAL_SUCCESS) {
      cnxState = CONNECT;
      return true;
    }
    mmcStop(mmcp);
    chThdSleepMilliseconds(100);
  }

  return false;
}

bool sdio_disconnect(SdioDriver *mmcp)
{
  if (cnxState == STOP) {
    return true;
  }
  if (mmcDisconnect(mmcp) != HAL_SUCCESS) {
    return false;
  }
  mmcStop(mmcp);
  cnxState = STOP;
  return true;
}

bool is_card_inserted(SdioDriver *mmcp)
{
  return mmcIsCardInserted(mmcp);
}
