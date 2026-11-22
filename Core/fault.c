#include "fault.h"
#include "main.h"

void fault_outputs_off(void) {
    __disable_irq();
    /* A fatal exception cannot rely on TIM1's software freshness ISR. Remove
     * pulse drive; this is signal shutdown, not a claim of mechanical neutral. */
    if (RCC->APB2ENR & RCC_APB2ENR_TIM1EN) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        TIM1->CCER = 0;
        TIM1->DIER = 0;
    }
    /* Make any in-flight/late DMA SET harmless before stopping its timer.
     * Keep the pins as inputs with the board's gate pulldowns; never restore
     * outputs from this fatal path or wait for a HAL tick-based DMA abort. */
    if (RCC->AHB4ENR & RCC_AHB4ENR_GPIODEN) {
        GPIOD->MODER &= ~((3u<<18)|(3u<<20)|(3u<<22)|(3u<<24)|(3u<<26));
        GPIOD->BSRR = (uint32_t)(GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13)<<16;
    }
    if (RCC->APB1LENR & RCC_APB1LENR_TIM4EN) {
        TIM4->DIER = 0;
        TIM4->CR1 = 0;
    }
    __DSB();
}
