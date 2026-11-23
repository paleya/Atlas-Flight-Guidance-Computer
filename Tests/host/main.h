#pragma once
#include <stdint.h>

/* Peripherals touched by the runtime and sounder in the native lifecycle test. */
typedef struct { unsigned unused; } I2C_HandleTypeDef, SPI_HandleTypeDef, UART_HandleTypeDef,
                                    ADC_HandleTypeDef, IWDG_HandleTypeDef;
typedef struct { uint32_t ARR, CNT, EGR; } TestTimer;
typedef struct { unsigned unused; } GPIO_TypeDef;
extern GPIO_TypeDef test_sensor_port;
#define CS_ADXL375_GPIO_Port (&test_sensor_port)
#define CS_MMC5983_GPIO_Port (&test_sensor_port)
#define CS_LSM6DSV16B_GPIO_Port (&test_sensor_port)
enum { CS_ADXL375_Pin=1, CS_MMC5983_Pin=2, CS_LSM6DSV16B_Pin=4 };
typedef struct { TestTimer *Instance; unsigned Channel; } TIM_HandleTypeDef;
typedef struct { uint32_t OCMode, Pulse, OCPolarity; } TIM_OC_InitTypeDef;
enum { HAL_OK, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_OCMODE_PWM1, TIM_OCMODE_PWM2,
       TIM_OCPOLARITY_HIGH, TIM_EGR_UG, HAL_TIM_ACTIVE_CHANNEL_1, LSM6_INT1_Pin, BNO085_H_INTN_Pin };
#define __HAL_TIM_SET_AUTORELOAD(timer, n) ((timer)->Instance->ARR = (n))
#define __HAL_TIM_SET_COUNTER(timer, n) ((timer)->Instance->CNT = (n))
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->Instance->CNT)
#define __DMB() ((void)0)
uint32_t HAL_GetTick(void);
int HAL_I2C_Master_Transmit(I2C_HandleTypeDef *i2c, uint16_t address, uint8_t *data, uint16_t size, uint32_t timeout);
int HAL_I2C_Master_Receive(I2C_HandleTypeDef *i2c, uint16_t address, uint8_t *data, uint16_t size, uint32_t timeout);
int HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *timer, unsigned channel);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *timer, unsigned channel);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, unsigned channel);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, unsigned channel);
int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *timer, TIM_OC_InitTypeDef *config, unsigned channel);
void HAL_IWDG_Refresh(IWDG_HandleTypeDef *watchdog);
void Error_Handler(void);
enum { TIM6_DAC_IRQn=54 };
void NVIC_SetPendingIRQ(unsigned irq);
void HAL_NVIC_SetPriority(unsigned irq,unsigned priority,unsigned sub);
void HAL_NVIC_EnableIRQ(unsigned irq);
