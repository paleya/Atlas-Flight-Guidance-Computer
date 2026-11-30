#include "sensor_query.h"
#include "diagnostics.h"

Kind sensor_query_kind(Device device) {
    static const Kind kinds[] = {
        [DEV_LSM] = IMU, [DEV_ADXL] = HIGH_G, [DEV_MMC] = MAGNETIC,
        [DEV_MS] = PRESSURE, [DEV_BNO] = BNO_ROTATION, [DEV_GNSS] = GNSS, [DEV_ADC] = ADC_RAW
    };
    return device >= DEV_LSM && device <= DEV_ADC ? kinds[device] : KIND_COUNT;
}

const char *sensor_query_result(const Record *sample, uint64_t now) {
    if (!sample) return "SENSOR_NO_SAMPLE";
    if (sample->phase != CALIBRATION || sample->uptime_ms > now ||
        now - sample->uptime_ms > SENSOR_CHECK_MAX_AGE_MS) return "SENSOR_STALE";
    /* Raw ADC acquisition has no equivalent stationary plausibility test. */
    if (sample->kind == ADC_RAW) return "SENSOR_SAMPLE";
    switch (calibration_check(sample, now)) {
    case CHECK_PLAUSIBLE: return "SENSOR_OK";
    case CHECK_READING: return "SENSOR_CHECK_READING";
    default: return "SENSOR_NO_SAMPLE";
    }
}
