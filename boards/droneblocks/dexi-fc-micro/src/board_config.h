/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/


/**
 * @file board_config.h
 *
 * DroneBlocks DEXI FC Micro internal definitions.
 * Pin assignments come from the dexi-fc-micro netlist (U5 = STM32H743VIH6, TFBGA100).
 */

#pragma once

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

#include <stm32_gpio.h>

/* LEDs: anode on the MCU pin, cathode through 100R to GND, so drive high = on.
 * D12 blue on PA10 (LED0), D13 green on PC7 (LED1). There is no red LED. */
#define GPIO_LED_BLUE           /* PA10 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTA|GPIO_PIN10)
#define GPIO_LED_GREEN          /* PC7  */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTC|GPIO_PIN7)

#define BOARD_HAS_CONTROL_STATUS_LEDS      1
#define BOARD_ARMED_STATE_LED  LED_BLUE

/* ADC
 *
 * PC5 ADC12_INP8: VBAT sense, R14 100k / R15 10k from VCC_BAT, C22 100 nF
 * PB0 ADC12_INP9: ESC current (J3 pin 2) through R45 1k, C54 100 nF
 * VREF+ is bonded to VDDA in TFBGA100 (VDDA = Core_3V3 through FB1); VREFBUF stays off.
 */
#define SYSTEM_ADC_BASE STM32_ADC1_BASE
#define ADC1_CH(n)                  (n)

#define PX4_ADC_GPIO  \
	/* PC5 */  GPIO_ADC12_INP8, \
	/* PB0 */  GPIO_ADC12_INP9

#define ADC_BATTERY_VOLTAGE_CHANNEL     /* PC5 */  ADC1_CH(8)
#define ADC_BATTERY_CURRENT_CHANNEL     /* PB0 */  ADC1_CH(9)

#define ADC_CHANNELS \
	((1 << ADC_BATTERY_VOLTAGE_CHANNEL) | \
	 (1 << ADC_BATTERY_CURRENT_CHANNEL))

#define BOARD_BATTERY1_V_DIV         (11.0f)    /* (100k + 10k) / 10k */

/* PWM / DShot: TIM1 on J3. Outputs 1-4 = M1-M4 = J3 pins 4-7
 * = PE14 (CH4), PE11 (CH2), PE13 (CH3), PE9 (CH1). */
#define DIRECT_PWM_OUTPUT_CHANNELS   4
#define DIRECT_INPUT_TIMER_CHANNELS  4

#define BOARD_HAS_PWM  DIRECT_PWM_OUTPUT_CHANNELS

/* USB OTG FS: VBUS sensed on PA9 through R40 1k / R41 2k */
#define GPIO_OTGFS_VBUS         /* PA9 */ (GPIO_INPUT|GPIO_PULLDOWN|GPIO_SPEED_100MHz|GPIO_PORTA|GPIO_PIN9)

/* High-resolution timer: TIM2 has no pins on this board */
#define HRT_TIMER               2  /* use timer2 for the HRT */
#define HRT_TIMER_CHANNEL       1  /* use capture/compare channel 1 */

/* RC serial port: UART7 (RX PB3, TX PB4) on J7. No external inverter:
 * SBUS inversion is done in the USART (RXINV / TXINV via TIOCSINVERT). */
#define RC_SERIAL_PORT          "/dev/ttyS2"
#define BOARD_SUPPORTS_RC_SERIAL_PORT_OUTPUT

/* SD card: SDMMC1 4-bit, card detect PB7 (J10 DET_A, R55 10k pull-up, low = card in) */
#define GPIO_SDMMC1_NCD         /* PB7 */ (GPIO_INPUT|GPIO_PULLUP|GPIO_EXTI|GPIO_PORTB|GPIO_PIN7)

#define SDIO_SLOTNO             0  /* Only one slot */
#define SDIO_MINOR              0

/* This board provides a DMA pool and APIs */
#define BOARD_DMA_ALLOC_POOL_SIZE 5120

/* This board provides the board_on_reset interface */
#define BOARD_HAS_ON_RESET 1

#define PX4_GPIO_INIT_LIST { \
		PX4_ADC_GPIO,            \
		GPIO_OTGFS_VBUS,         \
	}

#define BOARD_ENABLE_CONSOLE_BUFFER

#define FLASH_BASED_PARAMS

#define BOARD_NUM_IO_TIMERS 1

__BEGIN_DECLS

#ifndef __ASSEMBLY__

int stm32_sdio_initialize(void);

extern void stm32_spiinitialize(void);

extern void stm32_usbinitialize(void);

extern void board_peripheral_reset(int ms);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
