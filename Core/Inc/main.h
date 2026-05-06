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
#include "stm32g4xx_hal.h"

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
#define LED0_Pin GPIO_PIN_0
#define LED0_GPIO_Port GPIOC
#define LED1_Pin GPIO_PIN_1
#define LED1_GPIO_Port GPIOC
#define LED2_Pin GPIO_PIN_2
#define LED2_GPIO_Port GPIOC
#define LED3_Pin GPIO_PIN_3
#define LED3_GPIO_Port GPIOC
#define LED4_Pin GPIO_PIN_0
#define LED4_GPIO_Port GPIOA
#define LED5_Pin GPIO_PIN_1
#define LED5_GPIO_Port GPIOA
#define LIMIT_LF_Pin GPIO_PIN_5
#define LIMIT_LF_GPIO_Port GPIOC
#define LIMIT_LB_Pin GPIO_PIN_0
#define LIMIT_LB_GPIO_Port GPIOB
#define LIMIT_RB_Pin GPIO_PIN_1
#define LIMIT_RB_GPIO_Port GPIOB
#define LIMIT_RF_Pin GPIO_PIN_2
#define LIMIT_RF_GPIO_Port GPIOB
#define ID0_Pin GPIO_PIN_6
#define ID0_GPIO_Port GPIOC
#define ID1_Pin GPIO_PIN_7
#define ID1_GPIO_Port GPIOC
#define ID2_Pin GPIO_PIN_8
#define ID2_GPIO_Port GPIOC
#define ID3_Pin GPIO_PIN_9
#define ID3_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

void default_fn(void);

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
