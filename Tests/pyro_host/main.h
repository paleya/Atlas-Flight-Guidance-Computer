#pragma once
#include <stdint.h>
typedef struct { volatile uint32_t DIER,CR1,PSC,ARR,EGR,SR,CNT; } TestTimer;
typedef struct { volatile uint32_t BSRR,MODER; } TestGpio;
typedef struct { volatile uint32_t CR; } TestDma;
typedef struct { unsigned Request,Direction,PeriphInc,MemInc,PeriphDataAlignment,MemDataAlignment,Mode,Priority,FIFOMode; } DmaInit;
typedef struct DMA_HandleTypeDef { TestDma *Instance; DmaInit Init; unsigned State;
    void (*XferCpltCallback)(struct DMA_HandleTypeDef *),(*XferErrorCallback)(struct DMA_HandleTypeDef *);
} DMA_HandleTypeDef;
typedef struct { unsigned Pin,Mode,Pull,Speed; } GPIO_InitTypeDef;
extern TestTimer test_timer; extern TestGpio test_gpio; extern TestDma test_dma;
#define TIM4 (&test_timer)
#define GPIOD (&test_gpio)
#define DMA1_Stream1 (&test_dma)
#define DMA_SxCR_EN 1u
#define GPIO_PIN_9 (1u<<9)
#define GPIO_PIN_10 (1u<<10)
#define GPIO_PIN_11 (1u<<11)
#define GPIO_PIN_12 (1u<<12)
#define GPIO_PIN_13 (1u<<13)
#define TIM_EGR_UG 1u
#define TIM_DIER_UDE 0x100u
#define TIM_CR1_CEN 1u
enum { HAL_OK, HAL_ERROR, HAL_DMA_STATE_BUSY, GPIO_MODE_OUTPUT_PP, GPIO_PULLDOWN, GPIO_SPEED_FREQ_LOW,
    DMA_REQUEST_TIM4_UP, DMA_MEMORY_TO_PERIPH, DMA_PINC_DISABLE, DMA_MINC_ENABLE,
    DMA_PDATAALIGN_WORD, DMA_MDATAALIGN_WORD, DMA_NORMAL, DMA_PRIORITY_VERY_HIGH, DMA_FIFOMODE_DISABLE,
    DMA1_Stream1_IRQn };
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMA1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM4_CLK_ENABLE() ((void)0)
#define __HAL_DBGMCU_UnFreeze_TIM4() ((void)0)
#define __DMB() ((void)0)
void HAL_GPIO_Init(TestGpio *,const GPIO_InitTypeDef *);
int HAL_DMA_Init(DMA_HandleTypeDef *);
int HAL_DMA_Start_IT(DMA_HandleTypeDef *,uintptr_t,uintptr_t,unsigned);
int HAL_DMA_Abort(DMA_HandleTypeDef *);
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *);
void HAL_NVIC_SetPriority(unsigned,unsigned,unsigned);
void HAL_NVIC_EnableIRQ(unsigned);
