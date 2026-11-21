/**
 * @file atlas_state_stand_in.h
 * @brief Stand-in for state estimation: fills AtlasStateEstimate straight from sensors, with no
 *        filtering, so control can run and be tested before the EKF exists.
 *
 * Sensor -> field (everything the roll controller needs):
 * - Roll rate     <- LSM6DSV16B gyro (deg/s, IMU axes) minus the still-time gyro bias, projected
 *                    on the nose axis; the nose axis is the mean accelerometer "up" while the
 *                    rocket stands still nose-up. So the board may be mounted in any orientation.
 * - Altitude MSL  <- MS5611 pressure as ISA pressure altitude (the density basis of the CFD).
 * - Airspeed      <- given by the caller: a fixed test value on the ground (real airspeed is 0
 *                    there), or any measurement; negative means unknown (not valid).
 * Not provided (left invalid for the EKF): all three body rates, attitude, velocity.
 *
 * Calibration (Source of Truth: the sensor layer calibrates on startup): feed every IMU sample
 * to AtlasStandIn_Calibrate() while the rocket stands still nose-up; it is ready after 2 s of
 * still samples. A sample counts as still when |gyro| < 5 deg/s and | |a| - 1 g | < 0.05 g.
 *
 * Major functions: AtlasStandIn_Reset, AtlasStandIn_Calibrate, AtlasStandIn_Ready,
 * AtlasStandIn_Estimate. Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_STATE_STAND_IN_H
#define ATLAS_STATE_STAND_IN_H

#include <stdbool.h>
#include <stdint.h>

#include "atlas_state_estimate.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Still-time calibration. */
typedef struct
{
    float gyro_bias_dps[3]; /**< Mean gyro while still. */
    float up_g[3];          /**< Mean accelerometer while still (nose direction on the pad). */
    float still_s;          /**< Still time accumulated. */
} AtlasStandInCalibration;

/** @brief Clear the calibration. @param c Calibration. */
void AtlasStandIn_Reset(AtlasStandInCalibration *c);
/**
 * @brief Add one IMU sample; averaged only while still (5 s time constant).
 * @param c Calibration. @param accel_g Accelerometer, IMU axes (g).
 * @param gyro_dps Gyro, IMU axes (deg/s). @param dt_s Time since the previous sample.
 * @return True if the sample was still and was averaged.
 */
bool AtlasStandIn_Calibrate(AtlasStandInCalibration *c, const float accel_g[3], const float gyro_dps[3], float dt_s);
/** @brief Calibrated: at least 2 s of still samples. @param c Calibration. @return True if ready. */
bool AtlasStandIn_Ready(const AtlasStandInCalibration *c);
/**
 * @brief Fill a state estimate from the latest sensor values.
 * @param c Calibration (roll rate is invalid until ready). @param gyro_dps Gyro, IMU axes.
 * @param pressure_pa MS5611 pressure (<= 0: altitude invalid). @param airspeed_m_s Airspeed
 *        to report (< 0: invalid). @param timestamp_us Gyro sample time. @param out Result.
 */
void AtlasStandIn_Estimate(const AtlasStandInCalibration *c, const float gyro_dps[3], float pressure_pa,
                           float airspeed_m_s, uint32_t timestamp_us, AtlasStateEstimate *out);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_STATE_STAND_IN_H */
