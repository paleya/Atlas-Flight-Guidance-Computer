#pragma once
#include <stdbool.h>
#include <stdint.h>
bool pyro_hw_init(void);
bool pyro_hw_start(uint8_t mask);
void pyro_hw_stop(void);
bool pyro_hw_busy(void);
bool pyro_hw_fault(void);
uint32_t pyro_hw_epoch(void);
