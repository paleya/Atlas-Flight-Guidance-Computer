#pragma once
#include "eskf.h"

enum { NAV_HISTORY = 64, NAV_OBSERVATIONS = 4 };
typedef struct {
    EskfState x;
    float p[ESKF_N][ESKF_N];
    bool high_g;
    BaroGuard baro_guard;
} NavEstimate;
typedef struct {
    bool magnetic;
    /* Acquisition-time physical qualification survives any trajectory replay.
     * Statistical NIS rejection remains eligible for later re-evaluation. */
    bool pressure_trusted;
    float value[3]; /* raw Body uT, or pressure in value[0] */
} NavObservation;
typedef struct {
    NavEstimate estimate;
    EskfImu imu; /* input from previous slot to this slot */
    NavObservation observations[NAV_OBSERVATIONS];
    unsigned count;
    uint32_t time_us, tick;
} NavSlot;
typedef struct {
    Eskf filter, replay;
    EskfAlignment alignment;
    NavSlot history[NAV_HISTORY];
    /* Transactional replay: live history stays usable until catch-up succeeds. */
    NavEstimate corrected[NAV_HISTORY];
    unsigned head, count, replay_start, replay_cursor;
    uint32_t tick, replay_tick, replay_start_tick, last_gnss_us, last_gnss_tick;
    bool replay_active, have_gnss;
} Navigation;

bool nav_init(Navigation *nav, const EskfConfig *config);
/* Call once after alignment, before the first prediction. */
EskfResult nav_start(Navigation *nav, uint32_t time_us);
EskfResult nav_predict(Navigation *nav, uint32_t time_us, const EskfImu *imu);
EskfResult nav_baro(Navigation *nav, float pressure_pa);
/* Acquisition quality must include observer speed/pressure qualification.
 * False is a permanent exclusion for this sample, including all GNSS replay. */
EskfResult nav_baro_qualified(Navigation *nav, float pressure_pa, bool trusted);
EskfResult nav_mag(Navigation *nav, const float raw_body_ut[3]);
/* All APIs have one owner. Add current baro/mag observations before starting or
 * advancing replay. GNSS epochs must increase; duplicate/out-of-order fixes fail.
 * The nearest retained IMU epoch is used (<=1.5 ms error). Never fuse at arrival. */
EskfResult nav_gnss_begin(Navigation *nav, uint32_t epoch_us, const float p[3],
                        const float v[3], const float variance[6]);
/* Bounded work per motion cycle; OK means committed, BUSY means still catching up.
 * A failed/expired replay never changes the live estimate or history. */
EskfResult nav_replay_advance(Navigation *nav, unsigned max_steps);

/* WGS84 -> pad NED in float. Difference integer geodetic coordinates BEFORE
 * conversion, then use stable trigonometric differences rather than subtracting
 * two Earth-sized float ECEF values. Input heights are ellipsoid mm. */
typedef struct {
    int32_t lat_e7, lon_e7, height_mm;
    float sin_lat, cos_lat, prime_vertical_m, height_m;
    bool valid;
} NavOrigin;
typedef struct {
    uint32_t pps_us, itow_ms;
    uint32_t candidate_pps_us, candidate_itow_ms;
    bool valid, candidate;
} NavTime;
bool nav_origin_set(NavOrigin *origin, const uint8_t pvt[92]);
bool nav_pvt_measurement(const NavOrigin *origin, const uint8_t pvt[92],
                         float p[3], float v[3], float variance[6]);
/* Associate a fully resolved whole-second PVT with a recent PPS hardware capture.
 * Subsequent 10-25 Hz PVT epochs use iTOW offsets, including GPS week rollover.
 * After a long outage/drift mismatch, two coherent forward whole-second
 * anchors are required before replacing the old timing reference. */
bool nav_time_anchor(NavTime *clock, const uint8_t pvt[92], uint32_t pps_us, uint32_t now_us);
bool nav_time_epoch(const NavTime *clock, uint32_t itow_ms, uint32_t now_us, uint32_t *epoch_us);
/* Rev 0.1 chip mounting -> requested X-nose frame; raw log axes stay unchanged. */
void nav_lsm_body(const int32_t raw_gyro[3], const int32_t raw_accel[3], EskfImu *imu);
void nav_adxl_body(const int32_t raw[3], float body[3]);
void nav_mmc_body(const int32_t raw[3], float body[3]);
