#pragma once
#include <stdint.h>

typedef struct { uint32_t RSR; } TestRCC;
typedef struct { uint32_t CCR; } TestSCB;
extern TestRCC test_rcc;
extern TestSCB test_scb;
#define RCC (&test_rcc)
#define SCB (&test_scb)
enum {
    RCC_RSR_BORRSTF = 1u << 21, RCC_RSR_PINRSTF = 1u << 22,
    RCC_RSR_PORRSTF = 1u << 23, RCC_RSR_SFTRSTF = 1u << 24,
    RCC_RSR_IWDG1RSTF = 1u << 26, RCC_RSR_WWDG1RSTF = 1u << 28,
    RCC_RSR_LPWRRSTF = 1u << 30, SCB_CCR_DC_Msk = 1u << 16
};
#define __DSB() ((void)0)
void __disable_irq(void);
void SCB_CleanDCache_by_Addr(volatile void *address, int32_t size);
void NVIC_SystemReset(void);
