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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define BUZZER_PWM_L_Pin GPIO_PIN_5
#define BUZZER_PWM_L_GPIO_Port GPIOE
#define BUZZER_PWM_H_Pin GPIO_PIN_6
#define BUZZER_PWM_H_GPIO_Port GPIOE
#define SENSE_8V4_Pin GPIO_PIN_0
#define SENSE_8V4_GPIO_Port GPIOC
#define SENSE_5V_SYS_Pin GPIO_PIN_1
#define SENSE_5V_SYS_GPIO_Port GPIOC
#define SENSE_3V3_SYS_Pin GPIO_PIN_0
#define SENSE_3V3_SYS_GPIO_Port GPIOA
#define PYRO_ARMED_SENSE_Pin GPIO_PIN_1
#define PYRO_ARMED_SENSE_GPIO_Port GPIOA
#define PYRO_CONT1_Pin GPIO_PIN_2
#define PYRO_CONT1_GPIO_Port GPIOA
#define PYRO_CONT2_Pin GPIO_PIN_3
#define PYRO_CONT2_GPIO_Port GPIOA
#define PYRO_CONT3_Pin GPIO_PIN_4
#define PYRO_CONT3_GPIO_Port GPIOA
#define PYRO_CONT4_Pin GPIO_PIN_6
#define PYRO_CONT4_GPIO_Port GPIOA
#define PYRO_CONT5_Pin GPIO_PIN_4
#define PYRO_CONT5_GPIO_Port GPIOC
#define SENSE_VIN_PROT_Pin GPIO_PIN_11
#define SENSE_VIN_PROT_GPIO_Port GPIOF
#define BNO085_H_INTN_Pin GPIO_PIN_0
#define BNO085_H_INTN_GPIO_Port GPIOG
#define BNO085_H_INTN_EXTI_IRQn EXTI0_IRQn
#define LORA_RX_Pin GPIO_PIN_11
#define LORA_RX_GPIO_Port GPIOB
#define BNO085_NRST_Pin GPIO_PIN_13
#define BNO085_NRST_GPIO_Port GPIOB
#define GNSS_TX_Pin GPIO_PIN_14
#define GNSS_TX_GPIO_Port GPIOB
#define GNSS_RX_Pin GPIO_PIN_15
#define GNSS_RX_GPIO_Port GPIOB
#define LORA_TX_Pin GPIO_PIN_8
#define LORA_TX_GPIO_Port GPIOD
#define UART_RX_EXT_Pin GPIO_PIN_0
#define UART_RX_EXT_GPIO_Port GPIOD
#define UART_TX_EXT_Pin GPIO_PIN_1
#define UART_TX_EXT_GPIO_Port GPIOD
#define LSM6_INT1_Pin GPIO_PIN_2
#define LSM6_INT1_GPIO_Port GPIOG
#define LSM6_INT1_EXTI_IRQn EXTI2_IRQn
#define GNSS_PPS_Pin GPIO_PIN_15
#define GNSS_PPS_GPIO_Port GPIOA
#define SD_DET_Pin GPIO_PIN_3
#define SD_DET_GPIO_Port GPIOD
#define USB_BUS_Pin GPIO_PIN_9
#define USB_BUS_GPIO_Port GPIOA
#define CS_LSM6DSV16B_Pin GPIO_PIN_10
#define CS_LSM6DSV16B_GPIO_Port GPIOG
#define CS_MMC5983_Pin GPIO_PIN_11
#define CS_MMC5983_GPIO_Port GPIOG
#define CS_ADXL375_Pin GPIO_PIN_12
#define CS_ADXL375_GPIO_Port GPIOG
#define CS_SPI_EXT_Pin GPIO_PIN_13
#define CS_SPI_EXT_GPIO_Port GPIOG

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
