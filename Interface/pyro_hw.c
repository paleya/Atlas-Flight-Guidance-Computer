#include "pyro_hw.h"
#include "main.h"
#define FIRE_PINS (GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13)
static DMA_HandleTypeDef dma;
static uint32_t words[2] __attribute__((aligned(32)));
static volatile uint32_t epoch;
static volatile bool busy,fault;
static bool initialized;
static void finished(DMA_HandleTypeDef *d) {
    (void)d; TIM4->DIER=0; TIM4->CR1=0; GPIOD->BSRR=(uint32_t)FIRE_PINS<<16;
    busy=false; epoch++;
}
static void failed(DMA_HandleTypeDef *d) {
    /* A stream fault must remove gate drive even if a delayed SET is pending. */
    GPIOD->MODER&=~((3u<<18)|(3u<<20)|(3u<<22)|(3u<<24)|(3u<<26));
    fault=true; finished(d);
}
bool pyro_hw_init(void) {
    if (initialized) return !fault;
    __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_DMA1_CLK_ENABLE(); __HAL_RCC_TIM4_CLK_ENABLE();
    GPIOD->BSRR=(uint32_t)FIRE_PINS<<16;
    GPIO_InitTypeDef pins={.Pin=FIRE_PINS,.Mode=GPIO_MODE_OUTPUT_PP,.Pull=GPIO_PULLDOWN,.Speed=GPIO_SPEED_FREQ_LOW};
    HAL_GPIO_Init(GPIOD,&pins);
    dma.Instance=DMA1_Stream1; dma.Init.Request=DMA_REQUEST_TIM4_UP;
    dma.Init.Direction=DMA_MEMORY_TO_PERIPH; dma.Init.PeriphInc=DMA_PINC_DISABLE; dma.Init.MemInc=DMA_MINC_ENABLE;
    dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_WORD; dma.Init.MemDataAlignment=DMA_MDATAALIGN_WORD;
    dma.Init.Mode=DMA_NORMAL; dma.Init.Priority=DMA_PRIORITY_VERY_HIGH; dma.Init.FIFOMode=DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&dma)!=HAL_OK) { fault=true; return false; }
    dma.XferCpltCallback=finished; dma.XferErrorCallback=failed;
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,5,0); HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    initialized=true; return true;
}
bool pyro_hw_start(uint8_t mask) {
    if (!initialized || fault || busy || !(mask&31u) || (mask&~31u) || (DMA1_Stream1->CR&DMA_SxCR_EN)) return false;
    TIM4->DIER=0; TIM4->CR1=0;
    TIM4->PSC=23999u; TIM4->ARR=1999u; /* 240MHz ->10kHz ->200ms between edges */
    TIM4->EGR=TIM_EGR_UG; TIM4->SR=0; TIM4->CNT=1999u;
    words[0]=(uint32_t)mask<<9; words[1]=(uint32_t)FIRE_PINS<<16;
    __DMB();
    if (HAL_DMA_Start_IT(&dma,(uintptr_t)words,(uintptr_t)&GPIOD->BSRR,2)!=HAL_OK) { fault=true; return false; }
    busy=true; epoch++; __HAL_DBGMCU_UnFreeze_TIM4();
    TIM4->DIER=TIM_DIER_UDE; TIM4->CR1=TIM_CR1_CEN;
    return true;
}
void pyro_hw_stop(void) {
    if (!initialized) return;
    /* Remove GPIO drive before stopping an in-flight DMA, then restore low only
     * after the stream can no longer write a delayed SET word. */
    const uint32_t modes=(3u<<18)|(3u<<20)|(3u<<22)|(3u<<24)|(3u<<26);
    GPIOD->MODER&=~modes;
    TIM4->DIER=0; TIM4->CR1=0;
    if (dma.State==HAL_DMA_STATE_BUSY && HAL_DMA_Abort(&dma)!=HAL_OK) fault=true;
    if (DMA1_Stream1->CR&DMA_SxCR_EN) fault=true;
    __DMB(); GPIOD->BSRR=(uint32_t)FIRE_PINS<<16;
    if (!fault) GPIOD->MODER|=(1u<<18)|(1u<<20)|(1u<<22)|(1u<<24)|(1u<<26);
    busy=false; epoch++;
}
bool pyro_hw_busy(void) { return busy; }
bool pyro_hw_fault(void) { return fault || !initialized; }
uint32_t pyro_hw_epoch(void) { return epoch; }
void DMA1_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&dma); }
