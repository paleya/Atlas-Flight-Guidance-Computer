#pragma once
#include <stdint.h>
typedef int *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
void xSemaphoreTake(SemaphoreHandle_t lock, uint32_t timeout);
void xSemaphoreGive(SemaphoreHandle_t lock);
