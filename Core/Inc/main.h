/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
/* ---------------------------------------------------------------------------
 * AD8232 lead-off detection.
 *
 * Wire the AD8232 LO+ and LO- outputs to PB4 and PB5 (both free on the Nucleo
 * Arduino header: D5 and D4). In DC lead-off mode the AD8232 drives these HIGH
 * when the corresponding electrode loses skin contact.
 *
 * Both pins are configured with an internal PULL-DOWN, so an unpopulated or
 * disconnected header reads "leads on" instead of latching a permanent alarm.
 * ------------------------------------------------------------------------- */
#define ECG_LO_P_Pin          GPIO_PIN_4
#define ECG_LO_P_GPIO_Port    GPIOB
#define ECG_LO_N_Pin          GPIO_PIN_5
#define ECG_LO_N_GPIO_Port    GPIOB

/* ---------------------------------------------------------------------------
 * Interrupt priority plan (NVIC group 4: all 4 bits are pre-emption bits).
 *
 * The 1 kHz sampling cadence is only deterministic if the ADC DMA stream can
 * pre-empt every other source. Everything that talks to a human - UART, OLED,
 * PPG - is allowed to be late. The old CubeMX default put ALL of these at 0,
 * which meant the ADC ISR could sit behind a 1024-byte I2C transfer.
 *
 *   0  DMA2_Stream0   ADC1 DMA half/complete  <- the heartbeat of the system
 *   1  ADC_IRQn       ADC error/overrun
 *   2  DMA1_Stream6   USART2 TX DMA
 *   2  USART2_IRQn    USART2 events
 *   3  DMA1_Stream7   I2C1 TX DMA (OLED frame)
 *   3  I2C1_EV/ER     I2C1 events and errors
 *  15  SysTick        HAL tick (CubeMX default)
 * ------------------------------------------------------------------------- */
#define PRIO_ADC_DMA      0u
#define PRIO_ADC          1u
#define PRIO_UART         2u
#define PRIO_I2C          3u
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
