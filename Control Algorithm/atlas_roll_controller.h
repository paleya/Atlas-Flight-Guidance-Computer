/**
 * @file atlas_roll_controller.h
 * @brief Roll-rate PID that outputs a desired body wrench (forces and moments), not fin angles.
 *
 * Following the Source of Truth architecture, the control law produces desired moments and
 * forces using the vehicle's inertia; atlas_fin_control.c turns them into fin deflections
 * with the CFD model. For the fin-tab test flight only the roll moment is commanded (stop the
 * roll); every other wrench component is zero. A pitch/yaw law, ADRC or MPC can replace this
 * file without touching the CFD model or the allocation.
 *
 * Body frame (Source of Truth): origin at the centre of the rocket's base, Y along the body
 * toward the nose, X along fin 0's span, Z = X cross Y. On the pad Y is ENU up, so a positive
 * roll rate is counterclockwise seen from above.
 *
 * Law: alpha = Kp e + I + Kd de/dt with e = rate_target - rate, dI/dt = Ki e, and
 * moment_y = roll inertia * alpha. Gains are in angular-acceleration units, so they do not
 * change with airspeed: the CFD inverse supplies the speed dependence. The integrator stops
 * while the fins are saturated in the direction it would grow (conditional anti-windup).
 *
 * Major functions: AtlasRollController_DefaultConfig, Init, Reset, Step.
 * Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_ROLL_CONTROLLER_H
#define ATLAS_ROLL_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Desired forces and moments on the rocket, body frame, about the CG. */
typedef struct
{
    float force_n[3];    /**< X, Y, Z. */
    float moment_n_m[3]; /**< About X, Y (roll), Z. */
} AtlasWrench;

/** @brief Gains and vehicle constants. */
typedef struct
{
    float roll_inertia_kg_m2;     /**< About the body axis. */
    float kp_per_s;               /**< Rate error -> angular acceleration. */
    float ki_per_s2;              /**< Integral of rate error -> angular acceleration. */
    float kd;                     /**< Rate-error derivative -> angular acceleration (0: off). */
    float derivative_filter_hz;   /**< First-order filter on the derivative term. */
    float integrator_limit_rad_s2; /**< |integrator| bound. */
    float max_moment_n_m;         /**< |roll moment| request bound. */
} AtlasRollControllerConfig;

/** @brief Controller state. */
typedef struct
{
    AtlasRollControllerConfig config;
    bool configured;
    bool have_error;
    float integrator_rad_s2;
    float last_error_rad_s;
    float derivative_rad_s2; /**< Filtered derivative term (Kd applied). */
} AtlasRollController;

/** @brief Fill starting gains. @param c Result. */
void AtlasRollController_DefaultConfig(AtlasRollControllerConfig *c);
/** @brief Validate and reset. @param s State. @param c Configuration (copied).
 * @return False on an invalid configuration. */
bool AtlasRollController_Init(AtlasRollController *s, const AtlasRollControllerConfig *c);
/** @brief Clear the integrator and derivative history. @param s State. */
void AtlasRollController_Reset(AtlasRollController *s);
/**
 * @brief One control update.
 * @param s State. @param rate_rad_s Measured roll rate about body +Y.
 * @param rate_target_rad_s Wanted roll rate (0 = stop the roll). @param dt_s Interval.
 * @param saturation_sign Sign of the last applied roll moment if the fins were at their limit,
 *        else 0 (anti-windup). @param out Desired wrench.
 * @return False if not configured or an input is invalid (out is zeroed).
 */
bool AtlasRollController_Step(AtlasRollController *s, float rate_rad_s, float rate_target_rad_s, float dt_s,
                              int saturation_sign, AtlasWrench *out);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_ROLL_CONTROLLER_H */
