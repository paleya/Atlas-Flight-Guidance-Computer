/**
 * @file atlas_roll_controller.c
 * @brief Roll-rate PID producing a desired body wrench; see atlas_roll_controller.h.
 *
 * Major functions: AtlasRollController_DefaultConfig, AtlasRollController_Init,
 * AtlasRollController_Reset, AtlasRollController_Step.
 */
#include "atlas_roll_controller.h"

#include <math.h>
#include <string.h>

/** @brief Fill starting gains. Kp 6/s with Ki = Kp^2/4 makes the rate loop critically damped
 * (time constant about 0.33 s) on a pure-inertia roll axis, leaving phase margin for the servo
 * and the 10 ms step. @param c Result. */
void AtlasRollController_DefaultConfig(AtlasRollControllerConfig *c)
{
    memset(c, 0, sizeof(*c));
    c->roll_inertia_kg_m2 = 0.08f;      /* ESTIMATE (earlier airframe): measure before flight. */
    c->kp_per_s = 6.0f;
    c->ki_per_s2 = 9.0f;
    c->kd = 0.0f;                       /* Gyro derivative is noisy; off until flight data says otherwise. */
    c->derivative_filter_hz = 20.0f;
    c->integrator_limit_rad_s2 = 20.0f; /* 1.6 N m at 0.08 kg m^2: covers fin misalignment torque. */
    c->max_moment_n_m = 20.0f;
}

/** @brief Validate and reset. @param s State. @param c Configuration.
 * @return False on an invalid configuration. */
bool AtlasRollController_Init(AtlasRollController *s, const AtlasRollControllerConfig *c)
{
    memset(s, 0, sizeof(*s));
    if (c == NULL || !(c->roll_inertia_kg_m2 > 0.0f) || !(c->kp_per_s >= 0.0f) || !(c->ki_per_s2 >= 0.0f) ||
        !(c->kd >= 0.0f) || !(c->derivative_filter_hz > 0.0f) || !(c->integrator_limit_rad_s2 >= 0.0f) ||
        !(c->max_moment_n_m > 0.0f))
        return false;
    s->config = *c;
    s->configured = true;
    return true;
}

/** @brief Clear the integrator and derivative history. @param s State. */
void AtlasRollController_Reset(AtlasRollController *s)
{
    s->integrator_rad_s2 = 0.0f;
    s->derivative_rad_s2 = 0.0f;
    s->last_error_rad_s = 0.0f;
    s->have_error = false;
}

/** @brief Bound a value. @param x Value. @param limit Positive bound. @return Bounded value. */
static float roll_limit(float x, float limit)
{
    return x > limit ? limit : (x < -limit ? -limit : x);
}

/** @brief One control update. @param s State. @param rate_rad_s Measured roll rate.
 * @param rate_target_rad_s Wanted roll rate. @param dt_s Interval.
 * @param saturation_sign Sign of the last applied moment when the fins were at their limit, else 0.
 * @param out Desired wrench. @return False if not configured or an input is invalid. */
bool AtlasRollController_Step(AtlasRollController *s, float rate_rad_s, float rate_target_rad_s, float dt_s,
                              int saturation_sign, AtlasWrench *out)
{
    memset(out, 0, sizeof(*out));
    if (!s->configured || !isfinite(rate_rad_s) || !isfinite(rate_target_rad_s) || !(dt_s > 0.0f) || dt_s > 1.0f)
        return false;
    const AtlasRollControllerConfig *c = &s->config;
    const float e = rate_target_rad_s - rate_rad_s;
    /* Conditional anti-windup: hold the integrator if growing it would push further into a
     * saturated fin (the integrator's push has the same sign as the saturated moment). */
    const float grow = c->ki_per_s2 * e;
    if (!((saturation_sign > 0 && grow > 0.0f) || (saturation_sign < 0 && grow < 0.0f)))
        s->integrator_rad_s2 = roll_limit(s->integrator_rad_s2 + grow * dt_s, c->integrator_limit_rad_s2);
    if (c->kd > 0.0f && s->have_error)
    {
        const float raw = c->kd * (e - s->last_error_rad_s) / dt_s;
        const float a = 1.0f - expf(-6.2831853f * c->derivative_filter_hz * dt_s);
        s->derivative_rad_s2 += a * (raw - s->derivative_rad_s2);
    }
    s->last_error_rad_s = e;
    s->have_error = true;
    const float alpha = c->kp_per_s * e + s->integrator_rad_s2 + s->derivative_rad_s2;
    out->moment_n_m[1] = roll_limit(c->roll_inertia_kg_m2 * alpha, c->max_moment_n_m);
    return true;
}
