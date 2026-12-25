/*
 * stm32f4xx_hal_conf.h - Selects which parts of the ST HAL are compiled in.
 *
 * Trimmed from ST's stm32f4xx_hal_conf_template.h: only the modules this
 * firmware uses, and the settings they need.
 */
#ifndef STM32F4XX_HAL_CONF_H
#define STM32F4XX_HAL_CONF_H

/* ---- Modules ---------------------------------------------------------- */
#define HAL_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED      /* SPI driver references DMA types */
#define HAL_FLASH_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_PCD_MODULE_ENABLED      /* USB device */
#define HAL_PWR_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_SPI_MODULE_ENABLED

/* ---- Oscillators ------------------------------------------------------ */
#define HSE_VALUE                   25000000U   /* Black Pill crystal; PLACEHOLDER */
#define HSE_STARTUP_TIMEOUT         100U        /* ms */
#define HSI_VALUE                   16000000U
#define LSI_VALUE                   32000U
#define LSE_VALUE                   32768U
#define LSE_STARTUP_TIMEOUT         5000U
#define EXTERNAL_CLOCK_VALUE        12288000U

/* ---- System ----------------------------------------------------------- */
#define VDD_VALUE                   3300U       /* mV */
#define TICK_INT_PRIORITY           0x0FU       /* SysTick: lowest priority */
#define USE_RTOS                    0U
#define PREFETCH_ENABLE             1U
#define INSTRUCTION_CACHE_ENABLE    1U
#define DATA_CACHE_ENABLE           1U
#define USE_SPI_CRC                 0U

/* Use the weak HAL_xxxCallback() functions, not run-time registration. */
#define USE_HAL_PCD_REGISTER_CALLBACKS  0U
#define USE_HAL_SPI_REGISTER_CALLBACKS  0U

/* ---- Parameter checking ----------------------------------------------- */
#ifdef USE_FULL_ASSERT
#define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
void assert_failed(uint8_t *file, uint32_t line);
#else
#define assert_param(expr) ((void)0U)
#endif

/* ---- Module headers --------------------------------------------------- */
#include "stm32f4xx_hal_rcc.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_dma.h"
#include "stm32f4xx_hal_cortex.h"
#include "stm32f4xx_hal_flash.h"
#include "stm32f4xx_hal_pwr.h"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_pcd.h"

#endif /* STM32F4XX_HAL_CONF_H */
