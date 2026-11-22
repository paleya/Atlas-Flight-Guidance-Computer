#include "servo_pwm.h"
#include "main.h"

static volatile uint32_t last_sample_us, timeouts;
static volatile uint8_t initialized, timed_out;
static volatile bool enabled=true;
static const uint16_t neutral[4]={1520,1520,1520,1520};

/* Caller excludes TIM1's watchdog ISR. UDIS prevents a hardware update from
 * transferring a partially written frame, which an IRQ mask alone cannot do. */
static void preload(const uint16_t p[4]) {
    uint32_t cr1=TIM1->CR1;
    TIM1->CR1=cr1|TIM_CR1_UDIS;
    __DMB();
    TIM1->CCR1=p[0]; TIM1->CCR2=p[1]; TIM1->CCR3=p[2]; TIM1->CCR4=p[3];
    __DMB();
    TIM1->CR1=cr1;
}
void servo_pwm_init(void) {
    if (initialized) return;
    __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_TIM1_FORCE_RESET(); __HAL_RCC_TIM1_RELEASE_RESET();
    TIM1->CR1=TIM_CR1_ARPE;
    TIM1->PSC=239u; TIM1->ARR=3002u; TIM1->RCR=0;
    TIM1->CCMR1=TIM_CCMR1_OC1M_1|TIM_CCMR1_OC1M_2|TIM_CCMR1_OC1PE|
                TIM_CCMR1_OC2M_1|TIM_CCMR1_OC2M_2|TIM_CCMR1_OC2PE;
    TIM1->CCMR2=TIM_CCMR2_OC3M_1|TIM_CCMR2_OC3M_2|TIM_CCMR2_OC3PE|
                TIM_CCMR2_OC4M_1|TIM_CCMR2_OC4M_2|TIM_CCMR2_OC4PE;
    preload(neutral);
    /* UG is used once while stopped, never to publish a running frame. */
    TIM1->EGR=TIM_EGR_UG; TIM1->SR=0;
    GPIO_InitTypeDef pins={.Pin=GPIO_PIN_9|GPIO_PIN_11|GPIO_PIN_13|GPIO_PIN_14,
        .Mode=GPIO_MODE_AF_PP,.Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_LOW,.Alternate=GPIO_AF1_TIM1};
    HAL_GPIO_Init(GPIOE,&pins);
    last_sample_us=TIM2->CNT; timeouts=0; timed_out=0; initialized=1;
    TIM1->CCER=TIM_CCER_CC1E|TIM_CCER_CC2E|TIM_CCER_CC3E|TIM_CCER_CC4E;
    TIM1->BDTR=TIM_BDTR_MOE;
    TIM1->DIER=TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM1_UP_IRQn,2,0); HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    TIM1->CR1|=TIM_CR1_CEN;
}
void servo_pwm_write(const uint16_t pulse_us[4], uint32_t stamp) {
    if (!initialized || !pulse_us) return;
    uint16_t bounded[4];
    for (unsigned i=0;i<4;i++) bounded[i]=pulse_us[i]<1000 ? 1000 : pulse_us[i]>2000 ? 2000 : pulse_us[i];
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    if (TIM2->CNT-stamp>4000u) {
        preload(neutral);
    } else {
        preload(bounded); last_sample_us=stamp; timed_out=0;
    }
    __set_PRIMASK(mask);
}
void servo_pwm_neutral(void) {
    if (!initialized) return;
    uint32_t mask=__get_PRIMASK(); __disable_irq(); preload(neutral); __set_PRIMASK(mask);
}
uint32_t servo_pwm_timeouts(void) { return timeouts; }
void TIM1_UP_IRQHandler(void) {
    TIM1->SR=~TIM_SR_UIF;
    TIM1->CCER=enabled ? TIM_CCER_CC1E|TIM_CCER_CC2E|TIM_CCER_CC3E|TIM_CCER_CC4E : 0u;
    if (TIM2->CNT-last_sample_us>4000u) {
        preload(neutral);
        if (!timed_out) { timeouts++; timed_out=1; }
    }
}
void servo_pwm_enable(bool on) {
    enabled=on;
    if (initialized && !on) TIM1->CCER=0;
}
