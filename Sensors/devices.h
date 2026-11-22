#pragma once
#include "runtime.h"
/* A poll returns false on bus/protocol failure. A device with no fresh data returns true. */
bool lsm_start(void);
bool lsm_poll(uint32_t sample_us);
typedef enum { SENSOR_NORMAL_READ, SENSOR_ARCHIVE_ONLY } SensorReadMode;
bool adxl_start(void);
bool adxl_poll(SensorReadMode mode);
bool mmc_start(void);
bool mmc_poll(SensorReadMode mode);
bool ms_start(void);
bool ms_poll(void);
int bno_start(void);
int bno_poll(void);
