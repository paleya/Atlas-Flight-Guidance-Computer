#pragma once
#include <stdint.h>
typedef struct { uint32_t TxState; } USBD_CDC_HandleTypeDef;
typedef struct { unsigned dev_state; void *pClassData; } USBD_HandleTypeDef;
enum { USBD_OK, USBD_FAIL, USBD_BUSY, USBD_STATE_CONFIGURED };
extern USBD_HandleTypeDef hUsbDeviceFS;
void USB_Device_PollVBUS(void);
void USB_Device_Disconnect(void);
