#include "devices.h"
#include "spi_registers.h"
#include "stationary.h"
#include "onboard.h"
static GyroCalibration calibration;
static bool collecting_bias;
static uint32_t last_sample_ms;
static const SpiChip chip = {&hspi3, CS_LSM6DSV16B_GPIO_Port, CS_LSM6DSV16B_Pin};
bool lsm_start(void) {
    calibration = (GyroCalibration){0};
    collecting_bias = true;
    last_sample_ms = HAL_GetTick();
    uint8_t id, reset = 1;
    if (!spi_read(chip, 0x8f, &id, 1) || id != 0x71 || !spi_write(chip, 0x12, 1)) {
        return false;
    }
    for (unsigned i = 0; i < 20 && (reset & 1); i++) {
        osDelay(1);
        if (!spi_read(chip, 0x92, &reset, 1)) {
            return false;
        }
    }
    /* BDU + auto-increment, 16 g, 2000 dps, native 960 Hz on both channels. */
    return !(reset & 1) && spi_configure(chip, 0x12, 0x44, 0x44) &&
           spi_configure(chip, 0x17, 3, 3) && spi_configure(chip, 0x15, 4, 0xf) &&
           spi_configure(chip, 0x10, 9, 0xf) && spi_configure(chip, 0x11, 9, 0xf) &&
           spi_configure(chip, 0x0d, 2, 3);
}
bool lsm_poll(uint32_t sample_us) {
    uint8_t status, data[14];
    if (!spi_read(chip, 0x9e, &status, 1)) {
        return false;
    }
    if ((status & 3) != 3) {
        estimator_gap(1);
        return HAL_GetTick() - last_sample_ms < 100u;
    }
    if (!spi_read(chip, 0xa0, data, sizeof data)) {
        return false;
    }
    last_sample_ms = HAL_GetTick();
    Record r = {.kind = IMU};
    for (unsigned i = 0; i < 7; i++) {
        r.value[i] = (int16_t)read_u16le(data + 2 * i);
    }
    estimator_step(&r,sample_us,current_phase());
    r.value[7] = (int32_t)sample_us;
    publish(&r);
    if (collecting_bias && current_phase() == CALIBRATION) {
        Record result = {.kind = GYRO_BIAS};
        if (stationary_sample(&calibration, &r.value[1], &r.value[4], result.value)) {
            result.value[3] = 96;
            publish(&result);
            collecting_bias = false;
        }
    }
    return true;
}
