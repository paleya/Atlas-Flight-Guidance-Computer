#include "stationary.h"
bool stationary_motion(const int32_t g[3], const int32_t a[3]) {
    int64_t norm2 = 0;
    for (unsigned i = 0; i < 3; i++) {
        norm2 += (int64_t)a[i] * a[i];
    }
    /* At the selected 16 g scale, one g is approximately 2049 counts. */
    if (norm2 < 1700LL * 1700 || norm2 > 2400LL * 2400) {
        return false;
    }
    for (unsigned i = 0; i < 3; i++) {
        if (g[i] < -40 || g[i] > 40) {
            return false;
        }
    }
    return true;
}
bool stationary_sample(GyroCalibration *c, const int32_t g[3], const int32_t a[3],
                       int32_t bias[3]) {
    if (!stationary_motion(g, a)) {
        *c = (GyroCalibration){0};
        return false;
    }
    for (unsigned i = 0; i < 3; i++) {
        c->sum[i] += g[i];
        c->squares[i] += (int64_t)g[i] * g[i];
    }
    if (++c->n < 96) {
        return false;
    }
    bool quiet = true;
    for (unsigned i = 0; i < 3; i++) {
        /* Reject windows with more than 3 raw counts RMS about the mean. */
        if (c->n * c->squares[i] - c->sum[i] * c->sum[i] > 9LL * c->n * c->n) {
            quiet = false;
        }
        bias[i] = (int32_t)(c->sum[i] / (int)c->n);
    }
    *c = (GyroCalibration){0};
    return quiet;
}
