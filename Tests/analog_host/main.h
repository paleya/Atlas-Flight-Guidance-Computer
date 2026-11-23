#pragma once
#include <stdint.h>
typedef struct { unsigned unused; } I2C_HandleTypeDef, SPI_HandleTypeDef, UART_HandleTypeDef,
    IWDG_HandleTypeDef, TIM_HandleTypeDef;
typedef struct { struct { unsigned ScanConvMode, NbrOfConversion, EOCSelection; } Init; } ADC_HandleTypeDef;
typedef struct { uint32_t Channel, Rank, SamplingTime, SingleDiff, OffsetNumber; } ADC_ChannelConfTypeDef;
enum { HAL_OK, HAL_ERROR, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_810CYCLES_5, ADC_SINGLE_ENDED,
    ADC_OFFSET_NONE, ADC_SCAN_DISABLE, ADC_EOC_SINGLE_CONV, ADC_CALIB_OFFSET,
    ADC_CHANNEL_VREFINT, ADC_CHANNEL_TEMPSENSOR };
extern uint16_t test_vref_cal;
#define VREFINT_CAL_ADDR (&test_vref_cal)
uint32_t HAL_GetTick(void);
int HAL_ADC_ConfigChannel(ADC_HandleTypeDef *adc, ADC_ChannelConfTypeDef *config);
int HAL_ADC_Start(ADC_HandleTypeDef *adc);
int HAL_ADC_Stop(ADC_HandleTypeDef *adc);
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc, uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc);
int HAL_ADC_Init(ADC_HandleTypeDef *adc);
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc, unsigned mode, unsigned single);
int HAL_ADC_Start_DMA(ADC_HandleTypeDef *adc, uint32_t *data, uint32_t count);
int HAL_ADC_Stop_DMA(ADC_HandleTypeDef *adc);
