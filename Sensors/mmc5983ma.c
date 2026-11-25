#include "devices.h"
#include "spi_registers.h"
#include "onboard.h"
enum { CONVERSION_TIMEOUT_MS = 100 };
static const SpiChip chip = {&hspi2, CS_MMC5983_GPIO_Port, CS_MMC5983_Pin};
static uint32_t started;
static unsigned samples;
static bool temperature;
static bool trigger(bool temp) {
    uint32_t now = HAL_GetTick();
    if (!spi_write(chip, 0x09, (uint8_t)(0x20 | (temp ? 2 : 1)))) return false;
    temperature = temp;
    started = now;
    return true;
}
static bool conversion_expired(void) {
    return HAL_GetTick() - started >= CONVERSION_TIMEOUT_MS;
}
bool mmc_start(void) {
    uint8_t id;
    if (!spi_read(chip, 0xaf, &id, 1) || id != 0x30 || !spi_write(chip, 0x0a, 0x80)) {
        return false;
    }
    osDelay(15);
    samples = 0;
    return spi_write(chip, 0x0a, 1) && trigger(false);
}
bool mmc_poll(SensorReadMode mode) {
    uint8_t data[7], status;
    if (!spi_read(chip, 0x88, &status, 1)) {
        return false;
    }
    if (!(status & (temperature ? 2 : 1))) {
        return !conversion_expired();
    }
    /* Ready stays set after completion. A new command clears it and starts
       a fresh conversion of the same kind without publishing the old value. */
    if (conversion_expired()) {
        return trigger(temperature);
    }
    if (!spi_read(chip, temperature ? 0x87 : 0x80, data, temperature ? 1 : sizeof data)) {
        return false;
    }
    if (conversion_expired()) {
        return trigger(temperature);
    }
    Record r = {.kind = temperature ? MAG_TEMP : MAGNETIC};
    if (temperature) {
        r.value[0] = data[0];
    } else {
        for (unsigned i = 0; i < 3; i++) {
            r.value[i] =
                (data[2 * i] << 10) | (data[2 * i + 1] << 2) | ((data[6] >> (6 - 2 * i)) & 3);
        }
        samples++;
    }
    if (!temperature && mode == SENSOR_NORMAL_READ) estimator_magnetic(&r,__HAL_TIM_GET_COUNTER(&htim2));
    r.value[temperature ? 1 : 3] = mode == SENSOR_ARCHIVE_ONLY;
    publish(&r);
    return trigger(!temperature && samples % 50 == 0);
}
