#pragma once
#include "runtime.h"
typedef struct {
    SPI_HandleTypeDef *bus;
    GPIO_TypeDef *port;
    uint16_t cs;
} SpiChip;
bool spi_read(SpiChip chip, uint8_t command, uint8_t *out, unsigned count);
bool spi_write(SpiChip chip, uint8_t reg, uint8_t value);
bool spi_configure(SpiChip chip, uint8_t reg, uint8_t value, uint8_t mask);
