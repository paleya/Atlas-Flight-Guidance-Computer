#pragma once
#include "record.h"

/* These functions inspect a supplied snapshot without touching a peripheral. */
Kind sensor_query_kind(Device device);
const char *sensor_query_result(const Record *sample, uint64_t now);
