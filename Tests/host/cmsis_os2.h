#pragma once
#include <stdint.h>
void osDelay(uint32_t ticks);
typedef void *osThreadId_t;
#define osFlagsWaitAny 0u
#define osFlagsError 0x80000000u
osThreadId_t osThreadGetId(void);
uint32_t osThreadFlagsClear(uint32_t flags);
uint32_t osThreadFlagsWait(uint32_t flags,uint32_t options,uint32_t timeout);
uint32_t osThreadFlagsSet(osThreadId_t thread,uint32_t flags);
