/**
 * @file atlas_state_stand_in.c
 * @brief Sensor-direct stand-in for state estimation; see atlas_state_stand_in.h.
 *
 * Major functions: AtlasStandIn_Reset, AtlasStandIn_Calibrate, AtlasStandIn_Ready,
 * AtlasStandIn_Estimate.
 */
#include "atlas_state_stand_in.h"

#include <math.h>
#include <string.h>

#define STAND_IN_TAU_S 5.0f
#define STAND_IN_READY_S 2.0f
#define STAND_IN_STILL_GYRO_DPS 5.0f
#define STAND_IN_STILL_ACCEL_G 0.05f
#define STAND_IN_MAX_DT_S 0.05f

/** @brief Clear the calibration. @param c Calibration. */
void AtlasStandIn_Reset(AtlasStandInCalibration *c)
{
    memset(c, 0, sizeof(*c));
}

/** @brief Add one IMU sample while still. @param c Calibration. @param accel_g Accelerometer (g).
 * @param gyro_dps Gyro (deg/s). @param dt_s Interval. @return True if averaged. */
bool AtlasStandIn_Calibrate(AtlasStandInCalibration *c, const float accel_g[3], const float gyro_dps[3], float dt_s)
{
    if (!(dt_s > 0.0f) || dt_s > STAND_IN_MAX_DT_S) return false;
    const float a = sqrtf(accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2]);
    const float w = sqrtf(gyro_dps[0] * gyro_dps[0] + gyro_dps[1] * gyro_dps[1] + gyro_dps[2] * gyro_dps[2]);
    if (!(fabsf(a - 1.0f) < STAND_IN_STILL_ACCEL_G) || !(w < STAND_IN_STILL_GYRO_DPS)) return false;
    /* Running mean for the first STAND_IN_TAU_S of still time (fast start), then exponential. */
    const float k = c->still_s < STAND_IN_TAU_S ? dt_s / (c->still_s + dt_s) : dt_s / STAND_IN_TAU_S;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        c->gyro_bias_dps[i] += k * (gyro_dps[i] - c->gyro_bias_dps[i]);
        c->up_g[i] += k * (accel_g[i] - c->up_g[i]);
    }
    c->still_s += dt_s;
    return true;
}

/** @brief Calibrated. @param c Calibration. @return True after 2 s of still samples. */
bool AtlasStandIn_Ready(const AtlasStandInCalibration *c)
{
    return c->still_s >= STAND_IN_READY_S;
}

/** @brief Fill a state estimate from sensor values. @param c Calibration. @param gyro_dps Gyro.
 * @param pressure_pa Pressure. @param airspeed_m_s Airspeed (< 0 invalid).
 * @param timestamp_us Sample time. @param out Result. */
void AtlasStandIn_Estimate(const AtlasStandInCalibration *c, const float gyro_dps[3], float pressure_pa,
                           float airspeed_m_s, uint32_t timestamp_us, AtlasStateEstimate *out)
{
    memset(out, 0, sizeof(*out));
    out->timestamp_us = timestamp_us;
    const float n = sqrtf(c->up_g[0] * c->up_g[0] + c->up_g[1] * c->up_g[1] + c->up_g[2] * c->up_g[2]);
    if (AtlasStandIn_Ready(c) && n > 0.5f)
    {
        float r = 0.0f;
        for (unsigned i = 0U; i < 3U; ++i) r += (gyro_dps[i] - c->gyro_bias_dps[i]) * c->up_g[i] / n;
        out->body_rate_rad_s[1] = r * 0.017453293f;
        if (isfinite(out->body_rate_rad_s[1])) out->valid |= ATLAS_STATE_ROLL_RATE;
    }
    if (pressure_pa > 0.0f && isfinite(pressure_pa))
    {
        out->altitude_msl_m = 44330.77f * (1.0f - powf(pressure_pa / 101325.0f, 0.190263f));
        out->valid |= ATLAS_STATE_ALTITUDE;
    }
    if (airspeed_m_s >= 0.0f && isfinite(airspeed_m_s))
    {
        out->airspeed_m_s = airspeed_m_s;
        out->valid |= ATLAS_STATE_AIRSPEED;
    }
}
