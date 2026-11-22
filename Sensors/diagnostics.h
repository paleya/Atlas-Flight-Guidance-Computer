#pragma once
#include "record.h"

typedef enum { CHECK_WAITING, CHECK_PLAUSIBLE, CHECK_READING } SensorCheck;
SensorCheck calibration_check(const Record *sample, uint64_t now);
