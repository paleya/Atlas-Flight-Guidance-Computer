/**
 * @file atlas_state_estimate.h
 * @brief The contract between state estimation and control: what the estimator provides,
 *        in which frame and units, and how validity is marked.
 *
 * Producers: the EKF (planned), or today a stand-in fed straight from sensors
 * (atlas_state_stand_in.h). Consumer: control (AtlasFinControl_InputFromState()). Control
 * never reads a sensor; swapping the stand-in for the EKF changes no control code.
 *
 * Frames (Source of Truth): body origin at the centre of the rocket's base, +Y along the body
 * toward the nose, +X along fin 0's span, +Z = X cross Y. World frame ENU. Rates follow the
 * right-hand rule, so a positive roll rate (about +Y) is counterclockwise seen from above.
 * Units SI. A field may be used only if its ATLAS_STATE_* bit is set in valid.
 *
 * Major functions: none (types only).
 */
#ifndef ATLAS_STATE_ESTIMATE_H
#define ATLAS_STATE_ESTIMATE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** valid bits. Roll control needs ROLL_RATE, AIRSPEED and ALTITUDE. */
#define ATLAS_STATE_ROLL_RATE  (1UL << 0) /**< body_rate_rad_s[1] (about the nose). */
#define ATLAS_STATE_BODY_RATES (1UL << 1) /**< All three body_rate_rad_s (needs the full IMU-to-body map). */
#define ATLAS_STATE_ATTITUDE   (1UL << 2) /**< attitude_body_to_enu. */
#define ATLAS_STATE_AIRSPEED   (1UL << 3) /**< airspeed_m_s. */
#define ATLAS_STATE_ALTITUDE   (1UL << 4) /**< altitude_msl_m. */
#define ATLAS_STATE_VELOCITY   (1UL << 5) /**< velocity_enu_m_s. */

/** @brief One state estimate. */
typedef struct
{
    uint32_t timestamp_us;          /**< Time of the newest measurement used (wraps). */
    uint32_t valid;                 /**< ATLAS_STATE_* bits. */
    float body_rate_rad_s[3];       /**< About body X, Y (roll), Z. */
    float attitude_body_to_enu[4];  /**< Unit quaternion w, x, y, z. */
    float airspeed_m_s;             /**< True airspeed (CFD input). */
    float altitude_msl_m;           /**< Above mean sea level (CFD input). */
    float velocity_enu_m_s[3];      /**< East, north, up. */
} AtlasStateEstimate;

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_STATE_ESTIMATE_H */
