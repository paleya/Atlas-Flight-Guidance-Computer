#include "diagnostics.h"
#include "stationary.h"

SensorCheck calibration_check(const Record *r, uint64_t now) {
    if (!r || r->uptime_ms > now || now - r->uptime_ms > SENSOR_CHECK_MAX_AGE_MS) return CHECK_WAITING;
    const int32_t *v = r->value;
    bool plausible;
    switch (r->kind) {
    case IMU:
        plausible = stationary_motion(v + 1, v + 4);
        break;
    case HIGH_G: {
        /* At 49 mg/count a stationary unit measures about 20 counts, in any orientation. */
        double norm2 = (double)v[0]*v[0] + (double)v[1]*v[1] + (double)v[2]*v[2];
        plausible = norm2 >= 16*16 && norm2 <= 25*25;
        break;
    }
    case MAGNETIC:
        plausible = v[0] > 0 && v[0] < 262143 && v[1] > 0 && v[1] < 262143 &&
                    v[2] > 0 && v[2] < 262143 &&
                    (v[0] != 131072 || v[1] != 131072 || v[2] != 131072);
        break;
    case PRESSURE:
        plausible = v[6] == 1 && v[2] >= 10000 && v[2] <= 120000;
        break;
    case BNO_ROTATION: {
        double norm2 = 0;
        for (unsigned i = 0; i < 4; i++) norm2 += (double)v[i]*v[i];
        plausible = v[4] >= 1 && v[4] <= 3 && norm2 >= 0.98*16384*16384 && norm2 <= 1.02*16384*16384;
        break;
    }
    case GNSS:
        plausible = gnss_fix_3d(r->pvt);
        break;
    default:
        return CHECK_WAITING;
    }
    return plausible ? CHECK_PLAUSIBLE : CHECK_READING;
}
