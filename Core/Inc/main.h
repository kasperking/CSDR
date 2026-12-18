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
#include "stm32h7xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LPF_A0_Pin GPIO_PIN_0
#define LPF_A0_GPIO_Port GPIOC
#define LPF_A1_Pin GPIO_PIN_1
#define LPF_A1_GPIO_Port GPIOC
#define BPF_SER_Pin GPIO_PIN_2
#define BPF_SER_GPIO_Port GPIOC
#define BPF_SCK_Pin GPIO_PIN_3
#define BPF_SCK_GPIO_Port GPIOC
#define HP_DET_Pin GPIO_PIN_3
#define HP_DET_GPIO_Port GPIOD
#define ALC_Pin GPIO_PIN_0
#define ALC_GPIO_Port GPIOA
#define SWR_FOR_Pin GPIO_PIN_1
#define SWR_FOR_GPIO_Port GPIOA
#define SWR_REF_Pin GPIO_PIN_2
#define SWR_REF_GPIO_Port GPIOA
#define VOLTAGE_IN_METER_Pin GPIO_PIN_3
#define VOLTAGE_IN_METER_GPIO_Port GPIOA
#define NTC_Pin GPIO_PIN_4
#define NTC_GPIO_Port GPIOA
#define CTL_SCK_Pin GPIO_PIN_5
#define CTL_SCK_GPIO_Port GPIOA
#define CTL_SDO_Pin GPIO_PIN_6
#define CTL_SDO_GPIO_Port GPIOA
#define GPS_CLK2_Pin GPIO_PIN_7
#define GPS_CLK2_GPIO_Port GPIOA
#define PA_BIAS_EN_Pin GPIO_PIN_10
#define PA_BIAS_EN_GPIO_Port GPIOA
#define BPF_RCLK_Pin GPIO_PIN_4
#define BPF_RCLK_GPIO_Port GPIOC
#define BPF_OE_Pin GPIO_PIN_5
#define BPF_OE_GPIO_Port GPIOC
#define ATT_LATCH_Pin GPIO_PIN_0
#define ATT_LATCH_GPIO_Port GPIOB
#define FAN_Pin GPIO_PIN_9
#define FAN_GPIO_Port GPIOB
#define T_R_SW_Pin GPIO_PIN_2
#define T_R_SW_GPIO_Port GPIOB
#define PTT_Pin GPIO_PIN_1
#define PTT_GPIO_Port GPIOE
#define DIT_Pin GPIO_PIN_0
#define DIT_GPIO_Port GPIOE
#define DAH_Pin GPIO_PIN_8
#define DAH_GPIO_Port GPIOB
#define PW_Pin GPIO_PIN_12
#define PW_GPIO_Port GPIOB
#define PW_HOLD_Pin GPIO_PIN_1
#define PW_HOLD_GPIO_Port GPIOB
#define ATU_OE_Pin GPIO_PIN_3
#define ATU_OE_GPIO_Port GPIOB
#define GPS_1PPS_Pin GPIO_PIN_4
#define GPS_1PPS_GPIO_Port GPIOB
#define LPF_A2_Pin GPIO_PIN_5
#define LPF_A2_GPIO_Port GPIOB
#define LCD_BL_Pin GPIO_PIN_9
#define LCD_BL_GPIO_Port GPIOC
#define ATU_RCLK_Pin GPIO_PIN_7
#define ATU_RCLK_GPIO_Port GPIOD
#define ENC_CH1_Pin GPIO_PIN_12
#define ENC_CH1_GPIO_Port GPIOD
#define ENC_CH2_Pin GPIO_PIN_13
#define ENC_CH2_GPIO_Port GPIOD
#define DAC_CS_Pin GPIO_PIN_14
#define DAC_CS_GPIO_Port GPIOB
#define ENC_SW_Pin GPIO_PIN_6
#define ENC_SW_GPIO_Port GPIOC
#define FLASH_CS_Pin GPIO_PIN_15
#define FLASH_CS_GPIO_Port GPIOA
#define FLASH_SCK_Pin GPIO_PIN_10
#define FLASH_SCK_GPIO_Port GPIOC
#define FLASH_MISO_Pin GPIO_PIN_11
#define FLASH_MISO_GPIO_Port GPIOC
#define FLASH_MOSI_Pin GPIO_PIN_12
#define FLASH_MOSI_GPIO_Port GPIOC
#define LCD_RESET_Pin GPIO_PIN_8
#define LCD_RESET_GPIO_Port GPIOC
#define AUDIO_SD_Pin GPIO_PIN_13
#define AUDIO_SD_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */
/* QSE carrier-null DC trim — TIM1 PWM, tự init trong tx_dc_trim.c (timer chạy
 * trước rồi mới chuyển chân sang AF1).  .ioc chỉ giữ chỗ PA8/PA9 dưới dạng
 * tín hiệu TIM1_CH1/CH2 mà KHÔNG bật TIM1 → CubeMX không sinh MX_TIM1_Init.
 * Đặt ở USER CODE để regen không làm mất (nếu regen cũng sinh, định nghĩa
 * trùng y hệt là hợp lệ trong C). */
#define Q_BIAS_Pin GPIO_PIN_8          /* TIM1_CH1 → U13 INA+ (tầng A = −Q) */
#define Q_BIAS_GPIO_Port GPIOA
#define I_BIAS_Pin GPIO_PIN_9          /* TIM1_CH2 → U13 INB+ (tầng B = −I) */
#define I_BIAS_GPIO_Port GPIOA
/* PD2 (U1 pin 83): chân GPIO DUY NHẤT còn trống trên LQFP100 (2026-12-15). */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
