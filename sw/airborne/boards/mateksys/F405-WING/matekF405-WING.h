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
 * see <http://www.gnu.org/licenses/>.
 */

/**
 * @file boards/mateksys/F405-WING/matekF405-WING.h
 *
 * Matek F405-WING (F405-SE / F405-WSE) running ChibiOS.
 *
 * Kept compatible with the bare-metal board file (boards/matek_f405_wing_v1.h)
 * so that an airframe can switch between the two by changing only the board
 * name of its "ap" target:
 *  - servo S1..S9 are servo no="0".."8" (same numbering as bare metal)
 *  - SPI slave 0 = IMU, 1 = OSD, 2 = SD card
 *  - ADC_1 = battery voltage, ADC_2 = current, ADC_3 = RSSI
 *
 * The SD card is wired to SPI3 (no SDIO on this MCU package) and is
 * driven by the ChibiOS MMC_SPI driver (see logger_sd_chibios, SDLOG_SPI).
 */

#ifndef CONFIG_MATEK_F405_WING_CHIBIOS_H
#define CONFIG_MATEK_F405_WING_CHIBIOS_H

#define BOARD_MATEK_F405_WING

/**
 * ChibiOS board file (pins), generated from board.cfg
 */
#include "board.h"

#define AHB_CLK STM32_HCLK

#define _CONCAT_BOARD_PARAM(_s1, _s2) _s1 ## _s2
#define CONCAT_BOARD_PARAM(_s1, _s2) _CONCAT_BOARD_PARAM(_s1, _s2)

/*
 * LEDs (active low)
 */
/* blue */
#ifndef USE_LED_1
#define USE_LED_1 1
#endif
#define LED_1_GPIO PAL_PORT(LINE_LED1)
#define LED_1_GPIO_PIN PAL_PAD(LINE_LED1)
#define LED_1_GPIO_ON gpio_clear
#define LED_1_GPIO_OFF gpio_set

/* red */
#ifndef USE_LED_2
#define USE_LED_2 1
#endif
#define LED_2_GPIO PAL_PORT(LINE_LED2)
#define LED_2_GPIO_PIN PAL_PAD(LINE_LED2)
#define LED_2_GPIO_ON gpio_clear
#define LED_2_GPIO_OFF gpio_set

/* LED strip pad used as a plain output */
#ifndef USE_LED_3
#define USE_LED_3 0
#endif
#define LED_3_GPIO PAL_PORT(LINE_LED3)
#define LED_3_GPIO_PIN PAL_PAD(LINE_LED3)
#define LED_3_GPIO_ON gpio_clear
#define LED_3_GPIO_OFF gpio_set

/* beeper (active high) */
#ifndef USE_LED_4
#define USE_LED_4 0
#endif
#define LED_4_GPIO PAL_PORT(LINE_BEEPER)
#define LED_4_GPIO_PIN PAL_PAD(LINE_BEEPER)
#define LED_4_GPIO_ON gpio_set
#define LED_4_GPIO_OFF gpio_clear

/*
 * ADCs
 */
#ifndef USE_ADC_1
#define USE_ADC_1 1
#endif
#if USE_ADC_1   // battery voltage
#define AD1_1_CHANNEL CONCAT_BOARD_PARAM(ADC_CHANNEL_IN, VBAT_MEAS_ADC_IN)
#define ADC_1 AD1_1
#define ADC_1_GPIO_PORT PAL_PORT(LINE_VBAT_MEAS)
#define ADC_1_GPIO_PIN PAL_PAD(LINE_VBAT_MEAS)
#endif

#ifndef USE_ADC_2
#define USE_ADC_2 1
#endif
#if USE_ADC_2   // current
#define AD1_2_CHANNEL CONCAT_BOARD_PARAM(ADC_CHANNEL_IN, CURRENT_MEAS_ADC_IN)
#define ADC_2 AD1_2
#define ADC_2_GPIO_PORT PAL_PORT(LINE_CURRENT_MEAS)
#define ADC_2_GPIO_PIN PAL_PAD(LINE_CURRENT_MEAS)
#endif

#ifndef USE_ADC_3
#define USE_ADC_3 1
#endif
#if USE_ADC_3   // RSSI
#define AD1_3_CHANNEL CONCAT_BOARD_PARAM(ADC_CHANNEL_IN, RSSI_ADC_IN)
#define ADC_3 AD1_3
#define ADC_3_GPIO_PORT PAL_PORT(LINE_RSSI)
#define ADC_3_GPIO_PIN PAL_PAD(LINE_RSSI)
#endif

/* ADC_4 on PA2 is the UART2 TX pad: only enable it if UART2 TX is not used */
#ifndef USE_ADC_4
#define USE_ADC_4 0
#endif
#if USE_ADC_4
#define AD1_4_CHANNEL ADC_CHANNEL_IN2
#define ADC_4 AD1_4
#define ADC_4_GPIO_PORT PAL_PORT(LINE_UART2_TX)
#define ADC_4_GPIO_PIN PAL_PAD(LINE_UART2_TX)
#endif

#ifndef ADC_CHANNEL_VSUPPLY
#define ADC_CHANNEL_VSUPPLY ADC_1
#endif
#ifndef ADC_CHANNEL_CURRENT
#define ADC_CHANNEL_CURRENT ADC_2
#endif
#ifndef CURRENT_ADC_IN
#define CURRENT_ADC_IN ADC_2
#endif

/* same scale factors as the bare-metal board file (1:11 divider) */
#define DefaultVoltageOfAdc(adc) (0.008830925f*adc)
#define DefaultMilliAmpereOfAdc(adc) (25.f*adc)

/*
 * PWM
 * S1..S9 -> servo index 0..8, as on bare metal.
 * S9 (PA8, TIM1) is disabled by default (shared with PPM input).
 */
#ifndef USE_PWM1
#define USE_PWM1 1
#endif
#ifndef USE_PWM2
#define USE_PWM2 1
#endif
#ifndef USE_PWM3
#define USE_PWM3 1
#endif
#ifndef USE_PWM4
#define USE_PWM4 1
#endif
#ifndef USE_PWM5
#define USE_PWM5 1
#endif
#ifndef USE_PWM6
#define USE_PWM6 1
#endif
#ifndef USE_PWM7
#define USE_PWM7 1
#endif
#ifndef USE_PWM8
#define USE_PWM8 1
#endif
#ifndef USE_PWM9
#define USE_PWM9 0
#endif

#define USE_PWM_TIM3  (USE_PWM3 || USE_PWM4)
#define USE_PWM_TIM4  (USE_PWM1 || USE_PWM2)
#define USE_PWM_TIM8  (USE_PWM5 || USE_PWM6)
#define USE_PWM_TIM12 (USE_PWM7 || USE_PWM8)
#define USE_PWM_TIM1  USE_PWM9

#if USE_PWM1
#define PWM_SERVO_0 0
#define PWM_SERVO_0_GPIO PAL_PORT(LINE_S1)
#define PWM_SERVO_0_PIN PAL_PAD(LINE_S1)
#define PWM_SERVO_0_AF AF_S1
#define PWM_SERVO_0_DRIVER CONCAT_BOARD_PARAM(PWMD, S1_TIM)
#define PWM_SERVO_0_CHANNEL (S1_TIM_CH-1)
#define PWM_SERVO_0_CONF CONCAT_BOARD_PARAM(pwmcfg, S1_TIM)
#endif

#if USE_PWM2
#define PWM_SERVO_1 1
#define PWM_SERVO_1_GPIO PAL_PORT(LINE_S2)
#define PWM_SERVO_1_PIN PAL_PAD(LINE_S2)
#define PWM_SERVO_1_AF AF_S2
#define PWM_SERVO_1_DRIVER CONCAT_BOARD_PARAM(PWMD, S2_TIM)
#define PWM_SERVO_1_CHANNEL (S2_TIM_CH-1)
#define PWM_SERVO_1_CONF CONCAT_BOARD_PARAM(pwmcfg, S2_TIM)
#endif

#if USE_PWM3
#define PWM_SERVO_2 2
#define PWM_SERVO_2_GPIO PAL_PORT(LINE_S3)
#define PWM_SERVO_2_PIN PAL_PAD(LINE_S3)
#define PWM_SERVO_2_AF AF_S3
#define PWM_SERVO_2_DRIVER CONCAT_BOARD_PARAM(PWMD, S3_TIM)
#define PWM_SERVO_2_CHANNEL (S3_TIM_CH-1)
#define PWM_SERVO_2_CONF CONCAT_BOARD_PARAM(pwmcfg, S3_TIM)
#endif

#if USE_PWM4
#define PWM_SERVO_3 3
#define PWM_SERVO_3_GPIO PAL_PORT(LINE_S4)
#define PWM_SERVO_3_PIN PAL_PAD(LINE_S4)
#define PWM_SERVO_3_AF AF_S4
#define PWM_SERVO_3_DRIVER CONCAT_BOARD_PARAM(PWMD, S4_TIM)
#define PWM_SERVO_3_CHANNEL (S4_TIM_CH-1)
#define PWM_SERVO_3_CONF CONCAT_BOARD_PARAM(pwmcfg, S4_TIM)
#endif

#if USE_PWM5
#define PWM_SERVO_4 4
#define PWM_SERVO_4_GPIO PAL_PORT(LINE_S5)
#define PWM_SERVO_4_PIN PAL_PAD(LINE_S5)
#define PWM_SERVO_4_AF AF_S5
#define PWM_SERVO_4_DRIVER CONCAT_BOARD_PARAM(PWMD, S5_TIM)
#define PWM_SERVO_4_CHANNEL (S5_TIM_CH-1)
#define PWM_SERVO_4_CONF CONCAT_BOARD_PARAM(pwmcfg, S5_TIM)
#endif

#if USE_PWM6
#define PWM_SERVO_5 5
#define PWM_SERVO_5_GPIO PAL_PORT(LINE_S6)
#define PWM_SERVO_5_PIN PAL_PAD(LINE_S6)
#define PWM_SERVO_5_AF AF_S6
#define PWM_SERVO_5_DRIVER CONCAT_BOARD_PARAM(PWMD, S6_TIM)
#define PWM_SERVO_5_CHANNEL (S6_TIM_CH-1)
#define PWM_SERVO_5_CONF CONCAT_BOARD_PARAM(pwmcfg, S6_TIM)
#endif

#if USE_PWM7
#define PWM_SERVO_6 6
#define PWM_SERVO_6_GPIO PAL_PORT(LINE_S7)
#define PWM_SERVO_6_PIN PAL_PAD(LINE_S7)
#define PWM_SERVO_6_AF AF_S7
#define PWM_SERVO_6_DRIVER CONCAT_BOARD_PARAM(PWMD, S7_TIM)
#define PWM_SERVO_6_CHANNEL (S7_TIM_CH-1)
#define PWM_SERVO_6_CONF CONCAT_BOARD_PARAM(pwmcfg, S7_TIM)
#endif

#if USE_PWM8
#define PWM_SERVO_7 7
#define PWM_SERVO_7_GPIO PAL_PORT(LINE_S8)
#define PWM_SERVO_7_PIN PAL_PAD(LINE_S8)
#define PWM_SERVO_7_AF AF_S8
#define PWM_SERVO_7_DRIVER CONCAT_BOARD_PARAM(PWMD, S8_TIM)
#define PWM_SERVO_7_CHANNEL (S8_TIM_CH-1)
#define PWM_SERVO_7_CONF CONCAT_BOARD_PARAM(pwmcfg, S8_TIM)
#endif

#if USE_PWM9
#define PWM_SERVO_8 8
#define PWM_SERVO_8_GPIO PAL_PORT(LINE_S9)
#define PWM_SERVO_8_PIN PAL_PAD(LINE_S9)
#define PWM_SERVO_8_AF AF_S9
#define PWM_SERVO_8_DRIVER CONCAT_BOARD_PARAM(PWMD, S9_TIM)
#define PWM_SERVO_8_CHANNEL (S9_TIM_CH-1)
#define PWM_SERVO_8_CONF CONCAT_BOARD_PARAM(pwmcfg, S9_TIM)
#endif

#define ACTUATORS_PWM_NB 9

/*
 * UARTs (pins are set up by board.h, these are for reconfiguration)
 */
#define UART1_GPIO_PORT_TX  PAL_PORT(LINE_UART1_TX)
#define UART1_GPIO_TX       PAL_PAD(LINE_UART1_TX)
#define UART1_GPIO_PORT_RX  PAL_PORT(LINE_UART1_RX)
#define UART1_GPIO_RX       PAL_PAD(LINE_UART1_RX)
#define UART1_GPIO_AF       AF_UART1_TX

#define UART2_GPIO_PORT_TX  PAL_PORT(LINE_UART2_TX)
#define UART2_GPIO_TX       PAL_PAD(LINE_UART2_TX)
#define UART2_GPIO_PORT_RX  PAL_PORT(LINE_UART2_RX)
#define UART2_GPIO_RX       PAL_PAD(LINE_UART2_RX)
#define UART2_GPIO_AF       AF_UART2_TX

#define UART3_GPIO_PORT_TX  PAL_PORT(LINE_UART3_TX)
#define UART3_GPIO_TX       PAL_PAD(LINE_UART3_TX)
#define UART3_GPIO_PORT_RX  PAL_PORT(LINE_UART3_RX)
#define UART3_GPIO_RX       PAL_PAD(LINE_UART3_RX)
#define UART3_GPIO_AF       AF_UART3_TX

#define UART4_GPIO_PORT_TX  PAL_PORT(LINE_UART4_TX)
#define UART4_GPIO_TX       PAL_PAD(LINE_UART4_TX)
#define UART4_GPIO_PORT_RX  PAL_PORT(LINE_UART4_RX)
#define UART4_GPIO_RX       PAL_PAD(LINE_UART4_RX)
#define UART4_GPIO_AF       AF_UART4_TX

#define UART5_GPIO_PORT_TX  PAL_PORT(LINE_UART5_TX)
#define UART5_GPIO_TX       PAL_PAD(LINE_UART5_TX)
#define UART5_GPIO_PORT_RX  PAL_PORT(LINE_UART5_RX)
#define UART5_GPIO_RX       PAL_PAD(LINE_UART5_RX)
#define UART5_GPIO_AF       AF_UART5_TX

#define UART6_GPIO_PORT_TX  PAL_PORT(LINE_UART6_TX)
#define UART6_GPIO_TX       PAL_PAD(LINE_UART6_TX)
#define UART6_GPIO_PORT_RX  PAL_PORT(LINE_UART6_RX)
#define UART6_GPIO_RX       PAL_PAD(LINE_UART6_RX)
#define UART6_GPIO_AF       AF_UART6_TX

/*
 * PPM input on PA8 (S9 pad, TIM1_CH1), when RADIO_CONTROL_TYPE_PPM
 */
#define RC_PPM_TICKS_PER_USEC 6
#define PPM_TIMER_FREQUENCY 6000000
#define PPM_CHANNEL ICU_CHANNEL_1
#define PPM_TIMER ICUD1

#define PWM_INPUT1_ICU            ICUD1
#define PWM_INPUT1_CHANNEL        ICU_CHANNEL_1
#define PWM_INPUT1_GPIO_PORT      PAL_PORT(LINE_S9)
#define PWM_INPUT1_GPIO_PIN       PAL_PAD(LINE_S9)
#define PWM_INPUT1_GPIO_AF        AF_S9

/*
 * Spektrum: no bind pin wired on this board
 */
#define SPEKTRUM_BIND_WAIT 30000

/*
 * I2C (STM32F4 I2Cv1 peripheral)
 */
#ifndef I2C1_CLOCK_SPEED
#define I2C1_CLOCK_SPEED 400000
#endif
#if I2C1_CLOCK_SPEED == 400000
#define I2C1_DUTY_CYCLE FAST_DUTY_CYCLE_2
#elif I2C1_CLOCK_SPEED == 100000
#define I2C1_DUTY_CYCLE STD_DUTY_CYCLE
#else
#error Invalid I2C1 clock speed
#endif
#define I2C1_CFG_DEF {        \
           OPMODE_I2C,        \
           I2C1_CLOCK_SPEED,  \
           I2C1_DUTY_CYCLE,   \
           }

#ifndef I2C2_CLOCK_SPEED
#define I2C2_CLOCK_SPEED 400000
#endif
#if I2C2_CLOCK_SPEED == 400000
#define I2C2_DUTY_CYCLE FAST_DUTY_CYCLE_2
#elif I2C2_CLOCK_SPEED == 100000
#define I2C2_DUTY_CYCLE STD_DUTY_CYCLE
#else
#error Invalid I2C2 clock speed
#endif
#define I2C2_CFG_DEF {        \
           OPMODE_I2C,        \
           I2C2_CLOCK_SPEED,  \
           I2C2_DUTY_CYCLE,   \
           }

/*
 * SPI
 */
// SPI1: IMU
#define SPI1_GPIO_AF          AF_SPI1_SCK
#define SPI1_GPIO_PORT_MISO   PAL_PORT(LINE_SPI1_MISO)
#define SPI1_GPIO_MISO        PAL_PAD(LINE_SPI1_MISO)
#define SPI1_GPIO_PORT_MOSI   PAL_PORT(LINE_SPI1_MOSI)
#define SPI1_GPIO_MOSI        PAL_PAD(LINE_SPI1_MOSI)
#define SPI1_GPIO_PORT_SCK    PAL_PORT(LINE_SPI1_SCK)
#define SPI1_GPIO_SCK         PAL_PAD(LINE_SPI1_SCK)

// SPI2: OSD (MAX7456)
#define SPI2_GPIO_AF          AF_SPI2_SCK
#define SPI2_GPIO_PORT_MISO   PAL_PORT(LINE_SPI2_MISO)
#define SPI2_GPIO_MISO        PAL_PAD(LINE_SPI2_MISO)
#define SPI2_GPIO_PORT_MOSI   PAL_PORT(LINE_SPI2_MOSI)
#define SPI2_GPIO_MOSI        PAL_PAD(LINE_SPI2_MOSI)
#define SPI2_GPIO_PORT_SCK    PAL_PORT(LINE_SPI2_SCK)
#define SPI2_GPIO_SCK         PAL_PAD(LINE_SPI2_SCK)

// SPI3: SD card
#define SPI3_GPIO_AF          AF_SPI3_SCK
#define SPI3_GPIO_PORT_MISO   PAL_PORT(LINE_SPI3_MISO)
#define SPI3_GPIO_MISO        PAL_PAD(LINE_SPI3_MISO)
#define SPI3_GPIO_PORT_MOSI   PAL_PORT(LINE_SPI3_MOSI)
#define SPI3_GPIO_MOSI        PAL_PAD(LINE_SPI3_MOSI)
#define SPI3_GPIO_PORT_SCK    PAL_PORT(LINE_SPI3_SCK)
#define SPI3_GPIO_SCK         PAL_PAD(LINE_SPI3_SCK)

// same slave numbering as the bare-metal board file
#define SPI_SELECT_SLAVE0_PORT  PAL_PORT(LINE_IMU_CS)
#define SPI_SELECT_SLAVE0_PIN   PAL_PAD(LINE_IMU_CS)
#define SPI_SELECT_SLAVE1_PORT  PAL_PORT(LINE_OSD_CS)
#define SPI_SELECT_SLAVE1_PIN   PAL_PAD(LINE_OSD_CS)
#define SPI_SELECT_SLAVE2_PORT  PAL_PORT(LINE_SDCARD_CS)
#define SPI_SELECT_SLAVE2_PIN   PAL_PAD(LINE_SDCARD_CS)

#ifndef USE_BARO_BOARD
#define USE_BARO_BOARD 0
#endif

/*
 * SD card on SPI3 (ChibiOS MMC_SPI driver)
 */
#define SDLOG_MMC_SPI_DRIVER    SPID3
#define SDLOG_MMC_SPI_CS_PORT   PAL_PORT(LINE_SDCARD_CS)
#define SDLOG_MMC_SPI_CS_PIN    PAL_PAD(LINE_SDCARD_CS)
// SPI3 runs from APB1 = 42 MHz: init at 42/128 = 328 kHz, then 42/4 = 10.5 MHz
#define SDLOG_MMC_SPI_LS_BR     (SPI_CR1_BR_2 | SPI_CR1_BR_1)
#define SDLOG_MMC_SPI_HS_BR     (SPI_CR1_BR_0)

// battery monitoring: close the log files when the battery is unplugged
#define SDLOG_BAT_ADC CONCAT_BOARD_PARAM(ADCD, VBAT_MEAS_ADC)
#define SDLOG_BAT_CHAN CONCAT_BOARD_PARAM(ADC_CHANNEL_IN, VBAT_MEAS_ADC_IN)
// USB power detection (do not power off when on USB)
#define SDLOG_USB_VBUS_PORT PAL_PORT(LINE_USB_VBUS)
#define SDLOG_USB_VBUS_PIN  PAL_PAD(LINE_USB_VBUS)
// USB mass-storage activity LED
#define SDLOG_USB_LED 2

/*
 * Actuators
 */
#define DEFAULT_ACTUATORS "modules/actuators/actuators_pwm.h"
#define ActuatorDefaultSet(_x,_y) ActuatorPwmSet(_x,_y)
#define ActuatorsDefaultInit() ActuatorsPwmInit()
#define ActuatorsDefaultCommit() ActuatorsPwmCommit()

#endif /* CONFIG_MATEK_F405_WING_CHIBIOS_H */
