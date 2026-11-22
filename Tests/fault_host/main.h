#pragma once
#include <stdint.h>
typedef struct { uint32_t APB2ENR,AHB4ENR,APB1LENR; } TestRcc;
typedef struct { uint32_t BDTR,CCER,DIER,CR1; } TestTimer;
typedef struct { uint32_t MODER,BSRR; } TestGpio;
extern TestRcc fault_rcc;
extern TestTimer fault_tim1,fault_tim4;
extern TestGpio fault_gpiod;
#define RCC (&fault_rcc)
#define TIM1 (&fault_tim1)
#define TIM4 (&fault_tim4)
#define GPIOD (&fault_gpiod)
#define RCC_APB2ENR_TIM1EN 1u
#define RCC_AHB4ENR_GPIODEN (1u<<3)
#define RCC_APB1LENR_TIM4EN (1u<<2)
#define TIM_BDTR_MOE (1u<<15)
#define GPIO_PIN_9 (1u<<9)
#define GPIO_PIN_10 (1u<<10)
#define GPIO_PIN_11 (1u<<11)
#define GPIO_PIN_12 (1u<<12)
#define GPIO_PIN_13 (1u<<13)
void __disable_irq(void);
void __DSB(void);
