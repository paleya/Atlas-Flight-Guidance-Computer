/* Register/DMA model: the hardware finishes the falling edge without its IRQ or task running. */
#include "main.h"
#include "pyro_hw.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"pyro DMA line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
TestTimer test_timer; TestGpio test_gpio; TestDma test_dma;
static DMA_HandleTypeDef *handle;
static uint32_t *source,*target,output;
static unsigned remaining,index,aborts;
static bool error;
void HAL_GPIO_Init(TestGpio *g,const GPIO_InitTypeDef *p) {
    CHECK(g==GPIOD && p->Pin==0x3e00 && p->Mode==GPIO_MODE_OUTPUT_PP && p->Pull==GPIO_PULLDOWN);
    g->MODER=0x05540000; /* PD9..13 output mode */
}
int HAL_DMA_Init(DMA_HandleTypeDef *d) {
    CHECK(d->Instance==DMA1_Stream1 && d->Init.Request==DMA_REQUEST_TIM4_UP && d->Init.Mode==DMA_NORMAL);
    CHECK(d->Init.Direction==DMA_MEMORY_TO_PERIPH && d->Init.MemInc==DMA_MINC_ENABLE && d->Init.PeriphInc==DMA_PINC_DISABLE);
    CHECK(d->Init.MemDataAlignment==DMA_MDATAALIGN_WORD && d->Init.PeriphDataAlignment==DMA_PDATAALIGN_WORD);
    handle=d; return HAL_OK;
}
int HAL_DMA_Start_IT(DMA_HandleTypeDef *d,uintptr_t src,uintptr_t dst,unsigned count) {
    CHECK(d==handle && count==2 && dst==(uintptr_t)&GPIOD->BSRR && !(TIM4->DIER&TIM_DIER_UDE));
    source=(uint32_t *)src; target=(uint32_t *)dst; index=0; remaining=count;
    d->State=HAL_DMA_STATE_BUSY; DMA1_Stream1->CR=DMA_SxCR_EN; return HAL_OK;
}
int HAL_DMA_Abort(DMA_HandleTypeDef *d) {
    CHECK(d==handle); aborts++; remaining=0; DMA1_Stream1->CR=0; d->State=0; return HAL_OK;
}
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *d) {
    if (error) d->XferErrorCallback(d); else { CHECK(!remaining); d->State=0; d->XferCpltCallback(d); }
}
void HAL_NVIC_SetPriority(unsigned irq,unsigned p,unsigned sub) { CHECK(irq==DMA1_Stream1_IRQn && p==5 && !sub); }
void HAL_NVIC_EnableIRQ(unsigned irq) { CHECK(irq==DMA1_Stream1_IRQn); }
static void edge(void) {
    CHECK((TIM4->CR1&TIM_CR1_CEN) && (TIM4->DIER&TIM_DIER_UDE));
    if (remaining && (DMA1_Stream1->CR&DMA_SxCR_EN)) {
        uint32_t word=source[index++]; *target=word; output=(output|(word&0xffffu))&~(word>>16);
        if (!--remaining) DMA1_Stream1->CR=0;
    }
}
void DMA1_Stream1_IRQHandler(void);
int main(void) {
    CHECK(pyro_hw_fault() && !pyro_hw_start(1)); CHECK(pyro_hw_init()); CHECK(!pyro_hw_fault());
    CHECK(!pyro_hw_start(0) && !pyro_hw_start(32));
    CHECK(pyro_hw_start(17) && pyro_hw_busy());
    CHECK(TIM4->PSC==23999 && TIM4->ARR==1999 && TIM4->CNT==1999);
    CHECK((uint64_t)(TIM4->PSC+1)*(TIM4->ARR+1)*1000/240000000==200);
    CHECK(!pyro_hw_start(2)); edge(); CHECK(output==0x2200);
    edge(); CHECK(output==0 && pyro_hw_busy()); /* Physical off while CPU remains stalled. */
    edge(); CHECK(output==0); DMA1_Stream1_IRQHandler(); CHECK(!pyro_hw_busy());
    CHECK(pyro_hw_start(2)); edge(); pyro_hw_stop(); CHECK(aborts==1 && !pyro_hw_busy());
    CHECK(!(DMA1_Stream1->CR&DMA_SxCR_EN) && GPIOD->BSRR==0x3e000000u);
    CHECK(pyro_hw_start(4)); error=true; DMA1_Stream1_IRQHandler();
    CHECK(pyro_hw_fault() && !(GPIOD->MODER&0x0ffc0000u) && !pyro_hw_start(1));
    puts("GPIO routing, two-edge DMA pulse width, stalled CPU and DMA fault shutdown passed");
}
