/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usb_device.c
  * @version        : v1.0_Cube
  * @brief          : This file implements the USB Device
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

#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

/* USER CODE BEGIN Includes */
#include "main.h"
#include <stdbool.h>

/* USER CODE END Includes */

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/

/* USER CODE END PFP */

/* USB Device Core handle declaration. */
USBD_HandleTypeDef hUsbDeviceFS;

/*
 * -- Insert your variables declaration here --
 */
/* USER CODE BEGIN 0 */

static bool usb_initialized;

static bool usb_host_powered(void)
{
  return HAL_GPIO_ReadPin(USB_BUS_GPIO_Port, USB_BUS_Pin) == GPIO_PIN_SET;
}

void USB_Device_Disconnect(void)
{
  if (!usb_initialized) return;
  HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
  if (USBD_DeInit(&hUsbDeviceFS) != USBD_OK) Error_Handler();
  /* The non-composite ST stack leaves class counters and endpoint bookkeeping set. */
  hUsbDeviceFS = (USBD_HandleTypeDef){0};
  usb_initialized = false;
}

void USB_Device_PollVBUS(void)
{
  bool powered = usb_host_powered();
  if (powered == usb_initialized) return;

  if (powered) {
    MX_USB_DEVICE_Init();
    usb_initialized = true;
    /* VBUS may disappear while the PHY and descriptors are initialized. */
    if (usb_host_powered()) {
      if (USBD_Start(&hUsbDeviceFS) != USBD_OK) Error_Handler();
      return;
    }
  }

  USB_Device_Disconnect();
}

/* USER CODE END 0 */

/*
 * -- Insert your external function declaration here --
 */
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/**
  * Initialize the USB device library and class with the data pull-up disconnected.
  * @retval None
  */
void MX_USB_DEVICE_Init(void)
{
  /* USER CODE BEGIN USB_DEVICE_Init_PreTreatment */
  /* USER CODE END USB_DEVICE_Init_PreTreatment */

  /* Prepare the device and CDC class. The transport owner attaches after checking PA9. */
  if (USBD_Init(&hUsbDeviceFS, &FS_Desc, DEVICE_FS) != USBD_OK)
  {
    Error_Handler();
  }
  if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK)
  {
    Error_Handler();
  }
  if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_Interface_fops_FS) != USBD_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN USB_DEVICE_Init_PostTreatment */

  /* USER CODE END USB_DEVICE_Init_PostTreatment */
}

/**
  * @}
  */

/**
  * @}
  */

