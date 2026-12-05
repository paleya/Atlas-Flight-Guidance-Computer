#include "runtime.h"
#include "FreeRTOS.h"
#include "task.h"
#include "rail_check.h"
#include "pyro_service.h"
#include "pyro_hw.h"
#include "stm32h7xx_ll_adc.h"

/* The linker places this aligned DMA1 target in AXI SRAM. D-cache is off. */
static uint16_t raw_dma[10] __attribute__((aligned(32)));
static volatile int completion;
static bool calibrated;
static RailWindow window;
static uint32_t generation;
static Continuity continuity_window;
static void adc_failed(int status) {
    /* A failed scan breaks qualification immediately, even if the preceding
       good sample has not reached its ordinary age limit yet. */
    calibrated = false;
    window = (RailWindow){0};
    continuity_window = (Continuity){0};
    taskENTER_CRITICAL();
    pyro_sense(HAL_GetTick(), &continuity_window);
    taskEXIT_CRITICAL();
    Record continuity = {.kind = CONTINUITY};
    publish(&continuity);
    set_device_status(DEV_ADC, status);
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *a) {
    if (a == &hadc1 && completion == 0) {
        completion = 1;
    }
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *a) {
    if (a == &hadc1) {
        completion = -1;
    }
}

static int32_t internal(uint32_t channel) {
    ADC_ChannelConfTypeDef c = {0};
    c.Channel = channel;
    c.Rank = ADC_REGULAR_RANK_1;
    c.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;
    c.SingleDiff = ADC_SINGLE_ENDED;
    c.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&hadc3, &c) != HAL_OK || HAL_ADC_Start(&hadc3) != HAL_OK) {
        HAL_ADC_Stop(&hadc3);
        return -1;
    }
    int32_t result =
        HAL_ADC_PollForConversion(&hadc3, 5) == HAL_OK ? (int32_t)HAL_ADC_GetValue(&hadc3) : -1;
    return HAL_ADC_Stop(&hadc3) == HAL_OK ? result : -1;
}
void acquire_adc(void) {
    uint32_t requested = setup_generation();
    if (generation != requested) {
        generation = requested;
        calibrated = false;
        window = (RailWindow){0};
        continuity_window = (Continuity){0};
    }
    if (!calibrated) {
        hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
        hadc3.Init.NbrOfConversion = 1;
        hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
        calibrated =
            HAL_ADC_Init(&hadc3) == HAL_OK &&
            HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) == HAL_OK &&
            HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) == HAL_OK;
        if (!calibrated) {
            adc_failed(1);
            return;
        }
    }
    completion = 0;
    uint32_t gate_epoch=pyro_hw_epoch(); bool quiet=!pyro_hw_busy();
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)raw_dma, 10) != HAL_OK) {
        HAL_ADC_Stop_DMA(&hadc1);
        adc_failed(2);
        return;
    }
    uint32_t start = HAL_GetTick();
    while (!completion && HAL_GetTick() - start < 15) {
        osDelay(1);
    }
    if (HAL_ADC_Stop_DMA(&hadc1) != HAL_OK || completion != 1) {
        adc_failed(2);
        return;
    }
    Record raw = {.kind = ADC_RAW};
    for (unsigned i = 0; i < 10; i++) {
        raw.value[i] = raw_dma[i];
    }
    raw.value[10] = internal(ADC_CHANNEL_VREFINT);
    raw.value[11] = internal(ADC_CHANNEL_TEMPSENSOR);
    publish(&raw);
    bool internal_valid = raw.value[10] > 0 && raw.value[11] >= 0;
    if (!internal_valid) calibrated = false;
    int32_t ref =
        raw.value[10] > 0 ? (3300L * *VREFINT_CAL_ADDR + raw.value[10] / 2) / raw.value[10] : -1;
    Record rail = {.kind = RAILS};
    rail.value[0] = ref >= 2800 && ref <= 3600 ? ref : -1;
    const unsigned num[] = {2, 59, 2, 758, 46, 57, 57, 57, 57, 57},
                   den[] = {1, 19, 1, 83, 5, 10, 10, 10, 10, 10};
    for (unsigned i = 0; i < 10; i++) {
        uint32_t divisor = 65535 * den[i];
        rail.value[i + 1] =
            (rail.value[0] < 0 || raw.value[i] >= 65520)
                ? -1
                : (int32_t)(((uint64_t)raw.value[i] * ref * num[i] + divisor / 2) / divisor);
    }
    publish(&rail);
    if (rail.phase == CALIBRATION) {
        Record check;
        check_rails(&window, &rail, &check);
        publish(&check);
    }
    /* Status is unknown between the two voltage bands or when the reference supply is absent. */
    Record continuity = {.kind = CONTINUITY};
    taskENTER_CRITICAL();
    quiet=quiet && !pyro_hw_busy() && gate_epoch==pyro_hw_epoch();
    continuity_update(&continuity_window,start,rail.value[5],&rail.value[6],quiet);
    for (unsigned i = 0; i < 5; i++) {
        continuity.value[i] = continuity_window.state[i];
    }
    pyro_sense(start,&continuity_window);
    taskEXIT_CRITICAL();
    publish(&continuity);
    set_device_status(DEV_ADC, internal_valid && rail.value[0] >= 0 ? 0 : 3);
}
