#include "devices.h"
#include "ms5611_math.h"
#include "onboard.h"

#define MS_ADDRESS (0x77u << 1)
static uint16_t prom[8];
static uint32_t d2, deadline;
static bool reading_pressure;
static bool command(uint8_t command) {
    return HAL_I2C_Master_Transmit(&hi2c1, MS_ADDRESS, &command, 1, 15) == HAL_OK;
}
static bool read_data(uint8_t reg, uint8_t *data, unsigned n) {
    return command(reg) &&
           HAL_I2C_Master_Receive(&hi2c1, MS_ADDRESS, data, (uint16_t)n, 15) == HAL_OK;
}
bool ms_start(void) {
    if (!command(0x1e)) {
        return false;
    }
    osDelay(4);
    Record r = {.kind = PRESSURE_PROM};
    for (unsigned i = 0; i < 8; i++) {
        uint8_t pair[2];
        if (!read_data((uint8_t)(0xa0 + 2 * i), pair, 2)) {
            return false;
        }
        prom[i] = (uint16_t)((pair[0] << 8) | pair[1]);
        r.value[i] = prom[i];
    }
    if (!ms_prom_valid(prom)) {
        return false;
    }
    publish(&r);
    reading_pressure = false;
    deadline = HAL_GetTick() + 10;
    return command(0x58);
}
bool ms_poll(void) {
    if ((int32_t)(HAL_GetTick() - deadline) < 0) {
        return true;
    }
    uint8_t bytes[3];
    if (!read_data(0, bytes, 3)) {
        return false;
    }
    uint32_t raw = ((uint32_t)bytes[0] << 16) | (bytes[1] << 8) | bytes[2];
    if (reading_pressure) {
        Record r = {.kind = PRESSURE, .value = {(int32_t)raw, (int32_t)d2}};
        if (!ms_compensate(prom, raw, d2, &r.value[2], &r.value[3])) {
            return false;
        }
        estimator_pressure(&r,__HAL_TIM_GET_COUNTER(&htim2));
        publish_pressure(&r);
    } else {
        d2 = raw;
    }
    reading_pressure = !reading_pressure;
    deadline = HAL_GetTick() + 10;
    return command(reading_pressure ? 0x48 : 0x58);
}
