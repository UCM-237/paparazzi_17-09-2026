# Hey Emacs, this is a -*- makefile -*-
#
# matek_f405_wing_chibios.makefile
#
# Matek F405-WING (F405-SE / F405-WSE) running ChibiOS.
# The bare-metal (libopencm3) version of the same board is matek_f405_wing_v1.
#
# Differences with the bare-metal board, seen from the airframe:
#  - same servo numbering (S1 = servo no="0"), same SPI slave numbers,
#    same UART names, same board module (board_matek_f405_car)
#  - the SD card can be used with logger_sd_chibios (FAT files) and
#    read over USB as a mass-storage device
#
# Flashing: hold the BOOT button while plugging USB (ST DFU bootloader),
# then upload with FLASH_MODE=DFU-UTIL (default).
#

BOARD=mateksys
BOARD_VERSION=F405-WING
BOARD_DIR=$(BOARD)/$(BOARD_VERSION)
BOARD_CFG=\"boards/$(BOARD_DIR)/matekF405-WING.h\"

ARCH=chibios
$(TARGET).ARCHDIR = $(ARCH)

RTOS=chibios

## FPU on F4
USE_FPU=hard
USE_FPU_OPT= -mfpu=fpv4-sp-d16

USE_LTO ?= yes

$(TARGET).CFLAGS += -DPPRZLINK_ENABLE_FD

##############################################################################
# Architecture or project specific options
#
# Define project name here (target)
PROJECT = $(TARGET)

# Project specific files and paths (see Makefile.chibios for details)
CHIBIOS_BOARD_PLATFORM = STM32F4xx/platform.mk
CHIBIOS_BOARD_LINKER = STM32F405xG.ld
CHIBIOS_BOARD_STARTUP = startup_stm32f4xx.mk

##############################################################################
# Compiler settings
#
MCU  = cortex-m4

# default flash mode is via usb dfu bootloader
FLASH_MODE ?= DFU-UTIL
DFU_ADDR = 0x08000000
HAS_LUFTBOOT = FALSE

#
# default LED configuration
#
SDLOG_LED          ?= none
RADIO_CONTROL_LED  ?= none
BARO_LED           ?= none
AHRS_ALIGNER_LED   ?= 2
GPS_LED            ?= none
SYS_TIME_LED       ?= 1

#
# default UART configuration (same as matek_f405_wing_v1)
#
RADIO_CONTROL_SPEKTRUM_PRIMARY_PORT ?= UART2
SBUS_PORT ?= UART2

MODEM_PORT ?= UART6
MODEM_BAUD ?= B57600

GPS_PORT ?= UART1
GPS_BAUD ?= B38400

#
# SD card: on SPI3, through the ChibiOS MMC_SPI driver
#
SDLOG_SPI ?= TRUE
SDLOG_SDIO ?= MMCD1

#
# default actuator configuration
#
ACTUATORS ?= actuators_pwm
