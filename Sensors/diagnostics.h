#pragma once
#include "record.h"

typedef enum { CHECK_WAITING, CHECK_PLAUSIBLE, CHECK_READING } SensorCheck;
enum { SENSOR_CHECK_MAX_AGE_MS = 2000 };
SensorCheck calibration_check(const Record *sample, uint64_t now);
