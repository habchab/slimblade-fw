/*
 * board.h - Pin map and low-level board services.
 *
 * Target: STM32F401CCU6 ("Black Pill" style board, 25 MHz crystal).
 *
 * The sensor pins are the ones used in the 2020 STM32CubeIDE study
 * (STM32CubeIDE/workspace_1.4.0/3_integrated), which were verified with
 * real sensors.  The button and LED pins are PLACEHOLDERS; change them to
 * match your wiring.
 *
 * Each sensor board connects through a 10-pin 0.5 mm FFC:
 *     1 SCL   2 SDA   3 GND   4 NCS   5 3V3   6 5V
 *     7 SCLK  8 MOSI  9 MISO  10 MOTION (active low)
 * The ADNS-7550 core needs 5 V (VDD5); its I/O runs from the 3.3 V pin, so
 * the STM32 can be wired directly.
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

/* ---- Sensor A (far side) on SPI1 ------------------------------------- */
#define SENSOR_A_SPI            SPI1
#define SENSOR_A_SPI_AF         GPIO_AF5_SPI1
#define SENSOR_A_MOTION_PORT    GPIOA
#define SENSOR_A_MOTION_PIN     GPIO_PIN_3
#define SENSOR_A_NCS_PORT       GPIOA
#define SENSOR_A_NCS_PIN        GPIO_PIN_4
#define SENSOR_A_SCK_PORT       GPIOA
#define SENSOR_A_SCK_PIN        GPIO_PIN_5
#define SENSOR_A_MISO_PORT      GPIOA
#define SENSOR_A_MISO_PIN       GPIO_PIN_6
#define SENSOR_A_MOSI_PORT      GPIOA
#define SENSOR_A_MOSI_PIN       GPIO_PIN_7
/* SPI1 runs from APB2 (84 MHz): /128 = 656 kHz (sensor maximum 1 MHz). */
#define SENSOR_A_SPI_PRESCALER  SPI_BAUDRATEPRESCALER_128

/* ---- Sensor B (left side) on SPI2 ------------------------------------ */
#define SENSOR_B_SPI            SPI2
#define SENSOR_B_SPI_AF         GPIO_AF5_SPI2
#define SENSOR_B_SCK_PORT       GPIOB
#define SENSOR_B_SCK_PIN        GPIO_PIN_10
#define SENSOR_B_NCS_PORT       GPIOB
#define SENSOR_B_NCS_PIN        GPIO_PIN_12
#define SENSOR_B_MOTION_PORT    GPIOB
#define SENSOR_B_MOTION_PIN     GPIO_PIN_13
#define SENSOR_B_MISO_PORT      GPIOB
#define SENSOR_B_MISO_PIN       GPIO_PIN_14
#define SENSOR_B_MOSI_PORT      GPIOB
#define SENSOR_B_MOSI_PIN       GPIO_PIN_15
/* SPI2 runs from APB1 (42 MHz): /64 = 656 kHz. */
#define SENSOR_B_SPI_PRESCALER  SPI_BAUDRATEPRESCALER_64

/* ---- Buttons (PLACEHOLDERS) - switch to GND, internal pull-up -------- */
/* S1..S4 follow the silkscreen on the SlimBlade main board.  Which corner
 * each one is, and so which click it should send, is set in config.h.   */
#define BUTTON_S1_PORT          GPIOB
#define BUTTON_S1_PIN           GPIO_PIN_0
#define BUTTON_S2_PORT          GPIOB
#define BUTTON_S2_PIN           GPIO_PIN_1
#define BUTTON_S3_PORT          GPIOB
#define BUTTON_S3_PIN           GPIO_PIN_2
#define BUTTON_S4_PORT          GPIOB
#define BUTTON_S4_PIN           GPIO_PIN_3

/* ---- Status LED (PLACEHOLDER: Black Pill on-board LED, active low) --- */
#define LED_PORT                GPIOC
#define LED_PIN                 GPIO_PIN_13
#define LED_ACTIVE_LOW          1

/* ---- Buzzer - must be TIM1_CH1: PA8 AF1 (or PE9, not on this package).
 * The SlimBlade's is a TDK piezo switched by a transistor with a pull-up:
 * connect PA8 where U1 drove the transistor (PLACEHOLDER until probed).
 * Pin high = transistor on; it rests low between clicks. --------------- */
#define BUZZER_PORT             GPIOA
#define BUZZER_PIN              GPIO_PIN_8
#define BUZZER_AF               GPIO_AF1_TIM1

/* ---- Services --------------------------------------------------------- */

/* Clocks (84 MHz core, 48 MHz USB), GPIO, SPI1/2 and the microsecond timer. */
void board_init(void);

/* Busy-wait for a number of microseconds (uses the DWT cycle counter). */
void board_delay_us(uint32_t us);

/* Free-running CPU cycle counter (84 per microsecond, wraps every 51 s).
 * Differences are correct across the wrap if computed as uint32_t. */
#define BOARD_CYCLES_PER_US     84u     /* SYSCLK, see clock_init() */
static inline uint32_t board_cycles(void)
{
    return DWT->CYCCNT;
}

void board_led(bool on);

/* Halt with a fast-blinking LED.  Used for unrecoverable errors. */
void board_panic(void) __attribute__((noreturn));

/* The SPI handles, configured by board_init(). */
extern SPI_HandleTypeDef board_spi_a;
extern SPI_HandleTypeDef board_spi_b;

#endif /* BOARD_H */
