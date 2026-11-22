/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "runtime.h"
#include "usb_device.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for motion */
osThreadId_t motionHandle;
const osThreadAttr_t motion_attributes = {
  .name = "motion",
  .stack_size = 896 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for environment */
osThreadId_t environmentHandle;
const osThreadAttr_t environment_attributes = {
  .name = "environment",
  .stack_size = 1536 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for gnss */
osThreadId_t gnssHandle;
const osThreadAttr_t gnss_attributes = {
  .name = "gnss",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for radio */
osThreadId_t radioHandle;
const osThreadAttr_t radio_attributes = {
  .name = "radio",
  .stack_size = 1408 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for storage */
osThreadId_t storageHandle;
const osThreadAttr_t storage_attributes = {
  .name = "storage",
  .stack_size = 1536 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
extern void ReadMotionTask(void *argument);
extern void ReadEnvironmentTask(void *argument);
extern void ReadGnssTask(void *argument);
extern void RadioTask(void *argument);
extern void StorageTask(void *argument);
extern void PyroTask(void *argument);
static osThreadId_t pyroHandle;
static const osThreadAttr_t pyro_attributes={.name="pyro",.stack_size=768*4,.priority=(osPriority_t)osPriorityAboveNormal1};

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  app_init();
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of motion */
  motionHandle = osThreadNew(ReadMotionTask, NULL, &motion_attributes);

  /* creation of environment */
  environmentHandle = osThreadNew(ReadEnvironmentTask, NULL, &environment_attributes);

  /* creation of gnss */
  gnssHandle = osThreadNew(ReadGnssTask, NULL, &gnss_attributes);

  /* creation of radio */
  radioHandle = osThreadNew(RadioTask, NULL, &radio_attributes);

  /* creation of storage */
  storageHandle = osThreadNew(StorageTask, NULL, &storage_attributes);
  pyroHandle = osThreadNew(PyroTask, NULL, &pyro_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  if (!defaultTaskHandle || !motionHandle || !environmentHandle || !gnssHandle || !radioHandle || !storageHandle || !pyroHandle) Error_Handler();
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  (void)argument;
  MX_USB_DEVICE_Init();
  app_supervisor();
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
  (void)task; (void)name;
  Error_Handler();
}
void vApplicationMallocFailedHook(void) {
  Error_Handler();
}
/* USER CODE END Application */

