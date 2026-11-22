#pragma once
#include "runtime.h"
/* A poll returns false on bus/protocol failure. A device with no fresh data returns true. */
bool lsm_start(void);
bool lsm_poll(uint32_t sample_us);
bool adxl_start(void);
bool adxl_poll(void);
bool mmc_start(void);
bool mmc_poll(void);
bool ms_start(void);
bool ms_poll(void);
int bno_start(void);
int bno_poll(void);
