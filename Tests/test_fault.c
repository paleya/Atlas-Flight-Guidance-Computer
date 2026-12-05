#include "main.h"
#include "fault.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"fault line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
TestRcc fault_rcc;
TestTimer fault_tim1,fault_tim4;
TestGpio fault_gpiod;
static unsigned masked,barriers;
void __disable_irq(void) { masked++; }
void __DSB(void) { barriers++; }
int main(void) {
    for (unsigned enabled=0;enabled<8;enabled++) {
        fault_rcc=(TestRcc){enabled&1 ? RCC_APB2ENR_TIM1EN : 0,
            enabled&2 ? RCC_AHB4ENR_GPIODEN : 0,enabled&4 ? RCC_APB1LENR_TIM4EN : 0};
        fault_tim1=fault_tim4=(TestTimer){UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX};
        fault_gpiod=(TestGpio){UINT32_MAX,0};
        TestRcc before=fault_rcc;
        fault_outputs_off();
        CHECK(masked==enabled+1 && barriers==masked);
        CHECK(fault_rcc.APB2ENR==before.APB2ENR && fault_rcc.AHB4ENR==before.AHB4ENR &&
            fault_rcc.APB1LENR==before.APB1LENR); /* Never start a peripheral on a ground/early fault. */
        CHECK(fault_tim1.BDTR==(enabled&1 ? UINT32_MAX&~TIM_BDTR_MOE : UINT32_MAX));
        CHECK(fault_tim1.CCER==(enabled&1 ? 0 : UINT32_MAX));
        CHECK(fault_tim1.DIER==(enabled&1 ? 0 : UINT32_MAX));
        const uint32_t gates=(3u<<18)|(3u<<20)|(3u<<22)|(3u<<24)|(3u<<26);
        CHECK(fault_gpiod.MODER==(enabled&2 ? UINT32_MAX&~gates : UINT32_MAX));
        CHECK(fault_gpiod.BSRR==(enabled&2 ? 0x3e000000u : 0));
        CHECK(fault_tim4.DIER==(enabled&4 ? 0 : UINT32_MAX));
        CHECK(fault_tim4.CR1==(enabled&4 ? 0 : UINT32_MAX));
    }
    puts("fatal output shutdown checked for all peripheral initialization combinations");
    return 0;
}
