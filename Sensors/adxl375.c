#include "devices.h"
#include "spi_registers.h"
#include "onboard.h"
static const SpiChip chip = {&hspi2, CS_ADXL375_GPIO_Port, CS_ADXL375_Pin};
static uint32_t read_count, overrun_reads;
static uint32_t last_sample_ms;
bool adxl_start(void) {
    uint8_t id;
    last_sample_ms = HAL_GetTick();
    return spi_read(chip, 0x80, &id, 1) && id == 0xe5 && spi_configure(chip, 0x2d, 0, 8) &&
           spi_configure(chip, 0x31, 0x0b, 0x3f) && spi_configure(chip, 0x2c, 0x0e, 0x1f) &&
           spi_configure(chip, 0x38, 0, 0xc0) && /* latest XYZ, FIFO bypass */
           spi_configure(chip, 0x2d, 8, 8);
}
bool adxl_poll(SensorReadMode mode) {
    uint8_t ready, data[6];
    if (!spi_read(chip, 0xb0, &ready, 1)) {
        return false;
    }
    if (!(ready & 0x80)) {
        return HAL_GetTick() - last_sample_ms < 100u;
    }
    if (!spi_read(chip, 0xf2, data, sizeof data)) {
        return false;
    }
    last_sample_ms = HAL_GetTick();
    Record r = {.kind = HIGH_G};
    for (unsigned i = 0; i < 3; i++) {
        r.value[i] = (int16_t)read_u16le(data + 2 * i);
    }
    if (mode == SENSOR_NORMAL_READ) estimator_high_g(&r,__HAL_TIM_GET_COUNTER(&htim2));
    /* In bypass mode OVERRUN reports at least one overwritten conversion. */
    if (ready & 1u) overrun_reads++;
    r.value[3] = (int32_t)++read_count;
    r.value[4] = (int32_t)overrun_reads;
    r.value[5] = mode == SENSOR_ARCHIVE_ONLY;
    publish(&r);
    return true;
}
