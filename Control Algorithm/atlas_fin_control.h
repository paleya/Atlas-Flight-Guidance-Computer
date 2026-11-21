/**
 * @file atlas_fin_control.h
 * @brief Fin-tab control for the test flight: roll-rate PID -> desired wrench -> CFD inverse
 *        -> four fin deflections -> servo pulses.
 *
 * Pipeline per step (10 ms):
 * 1. Gate: enable (the caller's phase permission, coast only), valid inputs, and airspeed at
 *    or above the CFD minimum. Otherwise the fins slew back to 0 deg and the PID resets.
 * 2. atlas_roll_controller: roll-rate error -> desired body wrench (roll moment only).
 * 3. Allocation: every fin gets a quarter of the roll moment; the CFD model gives the
 *    deflection for it at the current airspeed and altitude (all four fins equal).
 * 4. Limits: +-max_deflection_deg, then a slew-rate limit; the model gives the roll moment
 *    actually produced, and saturation feeds the PID's anti-windup.
 * 5. Servo map: pulse = neutral + us_per_deg * deflection (sign of us_per_deg = servo
 *    direction, set from the pad fin check), clamped to the pulse range.
 *
 * Deflection sign is the CFD's: positive gives lift toward each fin's +z (x span out, y to the
 * nose, z = x cross y), i.e. a clockwise roll moment seen from above. Pitch, yaw and force
 * requests are carried in the wrench but not allocated in this version.
 *
 * Major functions: AtlasFinControl_InputFromState, DefaultConfig, Init, Reset, Step, Hold.
 * Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_FIN_CONTROL_H
#define ATLAS_FIN_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "atlas_fin_model.h"
#include "atlas_roll_controller.h"
#include "atlas_state_estimate.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATLAS_FIN_COUNT 4U

/** @brief Allocation limits and servo map. */
typedef struct
{
    AtlasRollControllerConfig roll;
    float max_deflection_deg;               /**< Commanded limit (CFD sampled up to 30 deg). */
    float slew_deg_per_s;                   /**< Deflection rate limit. */
    float min_airspeed_m_s;                 /**< No control below this (not below the CFD minimum). */
    float servo_neutral_us[ATLAS_FIN_COUNT];
    float servo_us_per_deg[ATLAS_FIN_COUNT]; /**< Sign = servo direction for +deflection. */
    float min_pulse_us, max_pulse_us;
} AtlasFinControlConfig;

/** @brief State-estimate inputs (from the current estimator now, the EKF later). */
typedef struct
{
    float roll_rate_rad_s;  /**< About body +Y (nose); + = counterclockwise from above. */
    float airspeed_m_s;     /**< True airspeed. */
    float altitude_msl_m;   /**< Altitude above mean sea level. */
    float dt_s;             /**< Time since the previous step. */
    bool rate_valid, airspeed_valid, altitude_valid;
    bool enable;            /**< Caller's phase permission (coast only for the test flight). */
} AtlasFinControlInput;

/** @brief What the step did. */
typedef enum
{
    ATLAS_FIN_CONTROL_OFF = 0,          /**< Not enabled by the caller: fins to 0. */
    ATLAS_FIN_CONTROL_ACTIVE = 1,       /**< Controlling roll. */
    ATLAS_FIN_CONTROL_LOW_AIRSPEED = 2, /**< Below min_airspeed_m_s: fins to 0. */
    ATLAS_FIN_CONTROL_INVALID_INPUT = 3, /**< Rate, airspeed, altitude or dt invalid: fins to 0. */
    ATLAS_FIN_CONTROL_NOT_CONFIGURED = 4
} AtlasFinControlState;

/** @brief Step result. */
typedef struct
{
    AtlasFinControlState state;
    AtlasWrench requested;                  /**< From the control law. */
    float roll_moment_n_m;                  /**< Produced by the applied deflections (CFD model). */
    float deflection_deg[ATLAS_FIN_COUNT];  /**< Applied (after limits). */
    uint16_t pulse_us[ATLAS_FIN_COUNT];
    float fin_loads[ATLAS_FIN_LOAD_COUNT];  /**< One fin's CFD loads at the applied deflection. */
    float integrator_rad_s2;
    bool saturated, rate_limited, airspeed_clamped, altitude_clamped;
} AtlasFinControlOutput;

/** @brief Controller state. */
typedef struct
{
    AtlasFinControlConfig config;
    bool configured;
    AtlasRollController roll;
    AtlasFinModelPoint model;
    float deflection_deg[ATLAS_FIN_COUNT];
    int saturation_sign;
} AtlasFinControl;

/**
 * @brief Controller input from a state estimate (the estimator/control boundary).
 * @param s Estimate (EKF or stand-in). @param dt_s Time since the previous control step.
 * @param enable Caller's permission (phase gate in flight, armed on the ground). @param in Result.
 */
void AtlasFinControl_InputFromState(const AtlasStateEstimate *s, float dt_s, bool enable, AtlasFinControlInput *in);
/** @brief Fill test-flight defaults (+-10 deg, 400 deg/s, KST 10 us/deg, 1500 us neutral).
 * @param c Result. */
void AtlasFinControl_DefaultConfig(AtlasFinControlConfig *c);
/** @brief Validate and reset. @param s State. @param c Configuration (copied).
 * @return False on an invalid configuration. */
bool AtlasFinControl_Init(AtlasFinControl *s, const AtlasFinControlConfig *c);
/** @brief Fins to 0 deg and PID cleared. @param s State. */
void AtlasFinControl_Reset(AtlasFinControl *s);
/** @brief One control step. @param s State. @param in Inputs. @param out Result. */
void AtlasFinControl_Step(AtlasFinControl *s, const AtlasFinControlInput *in, AtlasFinControlOutput *out);
/** @brief Command a fixed deflection on every fin (pad fin check, neutral), no PID or slew.
 * @param s State. @param deflection_deg Deflection (clamped to the limit). @param out Result. */
void AtlasFinControl_Hold(AtlasFinControl *s, float deflection_deg, AtlasFinControlOutput *out);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_FIN_CONTROL_H */
