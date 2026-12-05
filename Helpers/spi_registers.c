#include "spi_registers.h"
#include <string.h>
bool spi_read(SpiChip c, uint8_t cmd, uint8_t *out, unsigned count) {
    uint8_t tx[16] = {cmd}, rx[16];
    if (!count || count >= sizeof tx) {
        return false;
    }
    HAL_GPIO_WritePin(c.port, c.cs, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(c.bus, tx, rx, (uint16_t)(count + 1), 8);
    HAL_GPIO_WritePin(c.port, c.cs, GPIO_PIN_SET);
    if (status == HAL_OK) {
        memcpy(out, rx + 1, count);
    }
    return status == HAL_OK;
}
bool spi_write(SpiChip c, uint8_t reg, uint8_t value) {
    uint8_t bytes[] = {reg, value};
    HAL_GPIO_WritePin(c.port, c.cs, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(c.bus, bytes, sizeof bytes, 8);
    HAL_GPIO_WritePin(c.port, c.cs, GPIO_PIN_SET);
    return status == HAL_OK;
}
bool spi_configure(SpiChip c, uint8_t reg, uint8_t value, uint8_t mask) {
    uint8_t got;
    return spi_write(c, reg, value) && spi_read(c, reg | 0x80, &got, 1) &&
           ((got ^ value) & mask) == 0;
}
