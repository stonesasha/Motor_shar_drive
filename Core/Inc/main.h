/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_cordic.h"
#include "stm32g4xx_ll_crc.h"
#include "stm32g4xx_ll_hrtim.h"
#include "stm32g4xx_ll_tim.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_cortex.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_system.h"
#include "stm32g4xx_ll_utils.h"
#include "stm32g4xx_ll_pwr.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_dma.h"

#include "stm32g4xx_ll_exti.h"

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
#define BISSC_CLOCK_PERIOD 395
#define MOTOR_TIMER_PERIOD 56000
#define BRAKE_Pin GPIO_PIN_14
#define BRAKE_GPIO_Port GPIOC
#define nSD_Pin GPIO_PIN_15
#define nSD_GPIO_Port GPIOC
#define BRAKE_CUR_C_Pin GPIO_PIN_1
#define BRAKE_CUR_C_GPIO_Port GPIOA
#define BRAKE_CUR_Pin GPIO_PIN_2
#define BRAKE_CUR_GPIO_Port GPIOA
#define V12_MON_Pin GPIO_PIN_3
#define V12_MON_GPIO_Port GPIOA
#define V48_Pin GPIO_PIN_4
#define V48_GPIO_Port GPIOA
#define TOT_CUR_Pin GPIO_PIN_5
#define TOT_CUR_GPIO_Port GPIOA
#define V5_Pin GPIO_PIN_6
#define V5_GPIO_Port GPIOA
#define TOT_CUR_C_Pin GPIO_PIN_0
#define TOT_CUR_C_GPIO_Port GPIOB
#define M_PH3_H_Pin GPIO_PIN_12
#define M_PH3_H_GPIO_Port GPIOB
#define M_PH3_L_Pin GPIO_PIN_13
#define M_PH3_L_GPIO_Port GPIOB
#define MOT_PT1000_Pin GPIO_PIN_14
#define MOT_PT1000_GPIO_Port GPIOB
#define HS_PT1000_Pin GPIO_PIN_15
#define HS_PT1000_GPIO_Port GPIOB
#define BRAKE_SW_NO_Pin GPIO_PIN_6
#define BRAKE_SW_NO_GPIO_Port GPIOC
#define BRAKE_SW_NO_EXTI_IRQn EXTI9_5_IRQn
#define BRAKE_SW_NC_Pin GPIO_PIN_7
#define BRAKE_SW_NC_GPIO_Port GPIOC
#define BRAKE_SW_NC_EXTI_IRQn EXTI9_5_IRQn
#define M_PH1_H_Pin GPIO_PIN_8
#define M_PH1_H_GPIO_Port GPIOA
#define M_PH1_L_Pin GPIO_PIN_9
#define M_PH1_L_GPIO_Port GPIOA
#define M_PH2_H_Pin GPIO_PIN_10
#define M_PH2_H_GPIO_Port GPIOA
#define M_PH2_L_Pin GPIO_PIN_11
#define M_PH2_L_GPIO_Port GPIOA
#define MA_TIMER_Pin GPIO_PIN_4
#define MA_TIMER_GPIO_Port GPIOB
#define LED_Pin GPIO_PIN_5
#define LED_GPIO_Port GPIOB
#define USART1_TX_DBG_Pin GPIO_PIN_6
#define USART1_TX_DBG_GPIO_Port GPIOB
#define USART1_RX_DBG_Pin GPIO_PIN_7
#define USART1_RX_DBG_GPIO_Port GPIOB
#define BREAKE_GATE_Pin GPIO_PIN_9
#define BREAKE_GATE_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
void real_values_recalculation(void);
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
