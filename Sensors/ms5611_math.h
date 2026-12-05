#pragma once
#include <stdbool.h>
#include <stdint.h>
bool ms_prom_valid(const uint16_t c[8]);
bool ms_compensate(const uint16_t c[8], uint32_t d1, uint32_t d2, int32_t *pa, int32_t *centi_c);
