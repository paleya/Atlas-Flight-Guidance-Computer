#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Stage IDs are written into logs and telemetry: never renumber or reuse them.
 * ID 2 is retired. Older recorders wrote it as one "ascent" stage; the ascent is now
 * BOOST then COAST. */
typedef enum {
    CALIBRATION = 0, ON_PAD = 1, APOGEE = 3, DESCENT = 4, LANDED = 5, RECOVERED = 6,
    BOOST = 7, COAST = 8
} Phase;
/* Device IDs are also the order of the fields in DEVICES records. */
typedef enum { DEV_LSM = 1, DEV_ADXL, DEV_MMC, DEV_MS, DEV_BNO, DEV_GNSS, DEV_ADC } Device;
typedef enum {
    BOOT,
    IMU,
    HIGH_G,
    MAGNETIC,
    MAG_TEMP,
    PRESSURE,
    PRESSURE_PROM,
    BNO_ACCEL,
    BNO_GYRO,
    BNO_MAG,
    BNO_ROTATION,
    GNSS,
    PPS,
    ADC_RAW,
    RAILS,
    CONTINUITY,
    RADIO_METRICS,
    HEALTH,
    SENSOR_STATUS,
    PHASE_CHANGE,
    CLOCK_SYNC,
    DEVICES,
    NAV_TRACK,
    LOCATION,
    HEIGHT,
    GYRO_BIAS,
    SD_STATUS,
    APOGEE_REPORT,
    RAIL_CHECK,
    CAMERA_STATUS,
    FLIGHT_STATUS,
    LAST_LOCATION,
    CALIBRATION_CHECK,
    ESTIMATED_STATE,
    ESTIMATOR_STATUS,
    ROLL_CONTROL,
    SERVO_OUTPUT,
    ESTIMATOR_TIMING,
    ESTIMATED_MOTION,
    ESTIMATED_POLAR,
    ESTIMATED_ANGULAR,
    PYRO_STATUS,
    PYRO_CHANNEL_1,
    PYRO_CHANNEL_2,
    PYRO_CHANNEL_3,
    PYRO_CHANNEL_4,
    PYRO_CHANNEL_5,
    HIL_STATUS,
    HIL_TELEMETRY,
    KIND_COUNT
} Kind;

enum { PVT_BYTES = 92, RECORD_WORDS = 12, LINE_CAPACITY = 640 };
typedef struct {
    uint32_t sequence;
    uint64_t uptime_ms, utc_ms;
    Phase phase;
    Kind kind;
    int32_t value[RECORD_WORDS];
    uint8_t pvt[PVT_BYTES];
} Record;

#define CSV_HEADER "sequence,uptime_ms,utc_ms,phase,record,measurements\r\n"
const char *phase_name(Phase phase);
const char *kind_name(Kind kind);
/* Does not append a line ending. utc_ms == 0 denotes time not yet accepted. */
size_t record_csv(const Record *record, char *out, size_t capacity);
uint16_t read_u16le(const uint8_t *p);
uint32_t read_u32le(const uint8_t *p);
bool gnss_fix_3d(const uint8_t pvt[PVT_BYTES]);
