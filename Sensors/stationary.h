#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    unsigned n;
    int64_t sum[3], squares[3];
} GyroCalibration;
bool stationary_motion(const int32_t gyro[3], const int32_t accel[3]);
/* Estimate a diagnostic bias from 96 consecutive quiet samples in the chip frame. */
bool stationary_sample(GyroCalibration *c, const int32_t gyro[3], const int32_t accel[3],
                       int32_t bias[3]);
