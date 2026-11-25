#include "runtime.h"
#include "pyro_service.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"ADC line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
ADC_HandleTypeDef hadc1, hadc3;
uint16_t test_vref_cal = 20000;
static uint32_t tick;
static unsigned calibrations, internal_stops, sense_count;
static uint32_t internal_channel;
static int failure, status, critical;
static Continuity sensed;
static Record last_raw, last_rail;
enum { TEMPERATURE_TIMEOUT = 8 };
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc);
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc);
uint32_t HAL_GetTick(void) { return tick; }
void osDelay(uint32_t ms) { CHECK(ms == 1); tick += ms; }
void taskENTER_CRITICAL(void) { critical++; }
void taskEXIT_CRITICAL(void) { CHECK(critical > 0); critical--; }
uint32_t setup_generation(void) { return 0; }
void set_device_status(Device d, int result) { CHECK(d == DEV_ADC); status = result; }
void publish(Record *r) {
    CHECK((unsigned)r->kind < KIND_COUNT);
    r->uptime_ms = tick; r->phase = CALIBRATION;
    if (r->kind == ADC_RAW) last_raw = *r;
    if (r->kind == RAILS) last_rail = *r;
}
uint32_t pyro_hw_epoch(void) { return 0; }
bool pyro_hw_busy(void) { return false; }
void pyro_sense(uint32_t sample, const Continuity *c) { CHECK(critical && sample <= tick); sense_count++; sensed = *c; }
int HAL_ADC_Init(ADC_HandleTypeDef *adc) { CHECK(adc == &hadc3); return failure == 1 ? HAL_ERROR : HAL_OK; }
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc, unsigned mode, unsigned single) {
    CHECK((adc == &hadc1 || adc == &hadc3) && mode == ADC_CALIB_OFFSET && single == ADC_SINGLE_ENDED);
    calibrations++; return HAL_OK;
}
int HAL_ADC_ConfigChannel(ADC_HandleTypeDef *adc, ADC_ChannelConfTypeDef *c) {
    CHECK(adc == &hadc3 && c); internal_channel = c->Channel; return HAL_OK;
}
int HAL_ADC_Start(ADC_HandleTypeDef *adc) { CHECK(adc == &hadc3); return failure == 5 ? HAL_ERROR : HAL_OK; }
int HAL_ADC_Stop(ADC_HandleTypeDef *adc) { CHECK(adc == &hadc3); internal_stops++; return HAL_OK; }
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc, uint32_t timeout) {
    CHECK(adc == &hadc3 && timeout == 5);
    return failure == TEMPERATURE_TIMEOUT && internal_channel == ADC_CHANNEL_TEMPSENSOR ? HAL_ERROR : HAL_OK;
}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc) { CHECK(adc == &hadc3); return 20000; }
int HAL_ADC_Start_DMA(ADC_HandleTypeDef *adc, uint32_t *data, uint32_t count) {
    CHECK(adc == &hadc1 && count == 10);
    uint16_t *raw = (uint16_t *)data;
    for (unsigned i = 0; i < count; i++) raw[i] = i < 4 ? 32768 : i == 4 ? 25900 : 41800;
    if (failure == 2) return HAL_ERROR;
    if (failure == 6) { HAL_ADC_ErrorCallback(adc); HAL_ADC_ConvCpltCallback(adc); }
    else if (failure == 4) HAL_ADC_ErrorCallback(adc);
    else if (failure != 3) HAL_ADC_ConvCpltCallback(adc);
    return HAL_OK;
}
int HAL_ADC_Stop_DMA(ADC_HandleTypeDef *adc) { CHECK(adc == &hadc1); return failure == 7 ? HAL_ERROR : HAL_OK; }
static void scan(void) { tick += 20; acquire_adc(); }
int main(void) {
    for (int fault = 2; fault <= 7; fault++) {
        failure = 0;
        for (unsigned i = 0; i < 3; i++) scan();
        CHECK(!status && sensed.supply_present && sensed.state[0] == CONT_CLOSED);
        unsigned before = calibrations, published = sense_count, stopped = internal_stops;
        failure = fault; scan();
        CHECK(status && sense_count == published + 1 && !sensed.supply_present);
        for (unsigned i = 0; i < 5; i++) CHECK(sensed.state[i] == CONT_UNKNOWN);
        if (fault == 5) CHECK(internal_stops == stopped + 2);
        failure = 0; scan();
        CHECK(calibrations == before + 2 && sensed.state[0] == CONT_UNKNOWN);
    }
    failure = 2; scan();
    failure = 1; scan();
    CHECK(status == 1 && !sensed.supply_present);
    failure = 0;
    for (unsigned i = 0; i < 3; i++) scan();
    CHECK(!critical && !status && sensed.state[0] == CONT_CLOSED);
    unsigned before = calibrations, published = sense_count;
    failure = TEMPERATURE_TIMEOUT; scan();
    CHECK(status == 3 && last_raw.value[10] == 20000 && last_raw.value[11] == -1);
    CHECK(last_rail.value[0] == 3300 && sense_count == published + 1);
    CHECK(sensed.supply_present && sensed.state[0] == CONT_CLOSED);
    failure = 0; scan();
    CHECK(!status && calibrations == before + 2 && last_raw.value[11] == 20000);
    puts("ADC timeout, DMA error, start/calibration failure, and continuity recovery checked");
    return 0;
}
