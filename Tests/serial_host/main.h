#pragma once
#include <stdint.h>
typedef struct { unsigned gState; } UART_HandleTypeDef;
typedef struct { uint32_t CNT; } TestTimer;
typedef struct { TestTimer *Instance; } TIM_HandleTypeDef;
enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX };
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->Instance->CNT)
#define __DMB() ((void)0)
uint32_t HAL_GetTick(void);
int HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_AbortReceive(UART_HandleTypeDef *);
int HAL_UART_AbortTransmit(UART_HandleTypeDef *);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
