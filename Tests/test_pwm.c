#include "main.h"
#include "servo_pwm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"PWM line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
TestPwmTimer test_tim1,test_tim2;
static uint32_t mask,active[4],boundaries;
static unsigned configured,priority;
void HAL_GPIO_Init(unsigned port,const GPIO_InitTypeDef *p) {
    CHECK(port==GPIOE && p->Pin==0x6a00u && p->Alternate==GPIO_AF1_TIM1); configured++;
}
void HAL_NVIC_SetPriority(unsigned irq,unsigned p,unsigned sub) { CHECK(irq==TIM1_UP_IRQn && sub==0); priority=p; }
void HAL_NVIC_ClearPendingIRQ(unsigned irq) { CHECK(irq==TIM1_UP_IRQn); }
void HAL_NVIC_EnableIRQ(unsigned irq) { CHECK(irq==TIM1_UP_IRQn); }
uint32_t __get_PRIMASK(void) { return mask; }
void __set_PRIMASK(uint32_t m) { mask=m; }
void __disable_irq(void) { mask=1; }
static void update(void) {
    if (!(TIM1->CR1&TIM_CR1_UDIS)) {
        active[0]=TIM1->CCR1; active[1]=TIM1->CCR2; active[2]=TIM1->CCR3; active[3]=TIM1->CCR4;
    }
}
void __DMB(void) {
    uint32_t before[4]; memcpy(before,active,sizeof before);
    CHECK(TIM1->CR1&TIM_CR1_UDIS); update();
    CHECK(memcmp(before,active,sizeof before)==0); boundaries++;
}
void TIM1_UP_IRQHandler(void);
int main(void) {
    TIM2->CNT=UINT32_MAX-1000u; servo_pwm_init();
    CHECK(configured==1 && priority==2 && TIM1->PSC==239 && TIM1->ARR==3002);
    CHECK(TIM1->CCMR1==0x6868u && TIM1->CCMR2==0x6868u);
    CHECK(TIM1->CCER==0x1111u && TIM1->BDTR==TIM_BDTR_MOE && TIM1->DIER==1);
    CHECK((TIM1->CR1&(TIM_CR1_CEN|TIM_CR1_ARPE))==(TIM_CR1_CEN|TIM_CR1_ARPE));
    update(); for (unsigned i=0;i<4;i++) CHECK(active[i]==1520);
    const uint16_t command[4]={900,1300,1700,2100};
    uint32_t stamp=TIM2->CNT;
    TIM1->EGR=0; servo_pwm_write(command,stamp);
    CHECK(!mask && !TIM1->EGR && boundaries==4);
    for (unsigned i=0;i<4;i++) CHECK(active[i]==1520);
    update(); CHECK(active[0]==1000 && active[1]==1300 && active[2]==1700 && active[3]==2000);
    TIM2->CNT=stamp+4001u; TIM1_UP_IRQHandler();
    CHECK(servo_pwm_timeouts()==1 && active[0]==1000); /* preload transfers on NEXT update */
    update(); for (unsigned i=0;i<4;i++) CHECK(active[i]==1520);
    TIM1_UP_IRQHandler(); CHECK(servo_pwm_timeouts()==1);
    servo_pwm_write(command,stamp); update(); CHECK(active[0]==1520); /* stale caller cannot rearm */
    mask=1; servo_pwm_write(command,TIM2->CNT); CHECK(mask==1); mask=0;
    update(); CHECK(active[0]==1000);
    servo_pwm_neutral(); update(); for (unsigned i=0;i<4;i++) CHECK(active[i]==1520);
    servo_pwm_init(); CHECK(configured==1);
    servo_pwm_enable(false); CHECK(TIM1->CCER==0);
    TIM1_UP_IRQHandler(); CHECK(TIM1->CCER==0);
    servo_pwm_enable(true); CHECK(TIM1->CCER==0);
    TIM1_UP_IRQHandler(); CHECK(TIM1->CCER==0x1111u);
    puts("PWM3-6 routing, atomic preload, pulse bounds, timer wrap and stale-command neutral verified");
    return 0;
}
