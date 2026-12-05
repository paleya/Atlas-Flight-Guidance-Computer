#pragma once
#include <stdint.h>
typedef struct { volatile uint32_t CR1,PSC,ARR,RCR,CCMR1,CCMR2,CCR1,CCR2,CCR3,CCR4,EGR,SR,CCER,BDTR,DIER,CNT; } TestPwmTimer;
typedef struct { uint32_t Pin,Mode,Pull,Speed,Alternate; } GPIO_InitTypeDef;
extern TestPwmTimer test_tim1,test_tim2;
#define TIM1 (&test_tim1)
#define TIM2 (&test_tim2)
#define TIM_CR1_UDIS (1u<<1)
#define TIM_CR1_ARPE (1u<<7)
#define TIM_CR1_CEN 1u
#define TIM_CCMR1_OC1M_1 (1u<<5)
#define TIM_CCMR1_OC1M_2 (1u<<6)
#define TIM_CCMR1_OC1PE (1u<<3)
#define TIM_CCMR1_OC2M_1 (1u<<13)
#define TIM_CCMR1_OC2M_2 (1u<<14)
#define TIM_CCMR1_OC2PE (1u<<11)
#define TIM_CCMR2_OC3M_1 TIM_CCMR1_OC1M_1
#define TIM_CCMR2_OC3M_2 TIM_CCMR1_OC1M_2
#define TIM_CCMR2_OC3PE TIM_CCMR1_OC1PE
#define TIM_CCMR2_OC4M_1 TIM_CCMR1_OC2M_1
#define TIM_CCMR2_OC4M_2 TIM_CCMR1_OC2M_2
#define TIM_CCMR2_OC4PE TIM_CCMR1_OC2PE
#define TIM_EGR_UG 1u
#define TIM_SR_UIF 1u
#define TIM_DIER_UIE 1u
#define TIM_CCER_CC1E (1u<<0)
#define TIM_CCER_CC2E (1u<<4)
#define TIM_CCER_CC3E (1u<<8)
#define TIM_CCER_CC4E (1u<<12)
#define TIM_BDTR_MOE (1u<<15)
#define GPIO_PIN_9 (1u<<9)
#define GPIO_PIN_11 (1u<<11)
#define GPIO_PIN_13 (1u<<13)
#define GPIO_PIN_14 (1u<<14)
enum { GPIOE=1, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, GPIO_AF1_TIM1, TIM1_UP_IRQn };
#define __HAL_RCC_TIM1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM1_FORCE_RESET() ((void)0)
#define __HAL_RCC_TIM1_RELEASE_RESET() ((void)0)
void HAL_GPIO_Init(unsigned port,const GPIO_InitTypeDef *pins);
void HAL_NVIC_SetPriority(unsigned irq,unsigned priority,unsigned sub);
void HAL_NVIC_ClearPendingIRQ(unsigned irq);
void HAL_NVIC_EnableIRQ(unsigned irq);
uint32_t __get_PRIMASK(void);
void __set_PRIMASK(uint32_t mask);
void __disable_irq(void);
void __DMB(void);
