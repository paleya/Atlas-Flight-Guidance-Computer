/**
 * @file atlas_fin_control.c
 * @brief Fin-tab roll control: gating, CFD allocation, limits and servo map; see
 *        atlas_fin_control.h.
 *
 * Major functions: AtlasFinControl_DefaultConfig, AtlasFinControl_Init, AtlasFinControl_Reset,
 * AtlasFinControl_Step, AtlasFinControl_Hold.
 */
#include "atlas_fin_control.h"

#include <math.h>
#include <string.h>

/** @brief Controller input from a state estimate. @param s Estimate. @param dt_s Interval.
 * @param enable Permission. @param in Result. */
void AtlasFinControl_InputFromState(const AtlasStateEstimate *s, float dt_s, bool enable, AtlasFinControlInput *in)
{
    memset(in, 0, sizeof(*in));
    in->roll_rate_rad_s = s->body_rate_rad_s[1];
    in->airspeed_m_s = s->airspeed_m_s;
    in->altitude_msl_m = s->altitude_msl_m;
    in->dt_s = dt_s;
    in->rate_valid = (s->valid & (ATLAS_STATE_ROLL_RATE | ATLAS_STATE_BODY_RATES)) != 0U;
    in->airspeed_valid = (s->valid & ATLAS_STATE_AIRSPEED) != 0U;
    in->altitude_valid = (s->valid & ATLAS_STATE_ALTITUDE) != 0U;
    in->enable = enable;
}

/** @brief Fill test-flight defaults. @param c Result. */
void AtlasFinControl_DefaultConfig(AtlasFinControlConfig *c)
{
    memset(c, 0, sizeof(*c));
    AtlasRollController_DefaultConfig(&c->roll);
    c->max_deflection_deg = 10.0f;  /* CFD covers 30; 10 deg already gives ~6 N m at 200 m/s (4 fins). */
    c->slew_deg_per_s = 400.0f;     /* Below the KST X10's no-load speed at 8.4 V. */
    c->min_airspeed_m_s = AtlasFinModel_MinAirspeed();
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        c->servo_neutral_us[i] = 1500.0f;
        c->servo_us_per_deg[i] = 10.0f; /* KST X10: 10 us/deg; sign from the pad fin check. */
    }
    c->min_pulse_us = 1000.0f;
    c->max_pulse_us = 2000.0f;
}

/** @brief Validate and reset. @param s State. @param c Configuration.
 * @return False on an invalid configuration. */
bool AtlasFinControl_Init(AtlasFinControl *s, const AtlasFinControlConfig *c)
{
    memset(s, 0, sizeof(*s));
    if (c == NULL || !(c->max_deflection_deg > 0.0f) || c->max_deflection_deg > AtlasFinModel_MaxDeflection() ||
        !(c->slew_deg_per_s > 0.0f) || !(c->min_airspeed_m_s >= AtlasFinModel_MinAirspeed()) ||
        !(c->min_pulse_us > 0.0f) || !(c->max_pulse_us > c->min_pulse_us))
        return false;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        if (!(c->servo_neutral_us[i] >= c->min_pulse_us) || !(c->servo_neutral_us[i] <= c->max_pulse_us) ||
            !isfinite(c->servo_us_per_deg[i]) || c->servo_us_per_deg[i] == 0.0f)
            return false;
    }
    if (!AtlasRollController_Init(&s->roll, &c->roll)) return false;
    s->config = *c;
    s->configured = true;
    return true;
}

/** @brief Fins to 0 deg and PID cleared. @param s State. */
void AtlasFinControl_Reset(AtlasFinControl *s)
{
    AtlasRollController_Reset(&s->roll);
    memset(s->deflection_deg, 0, sizeof(s->deflection_deg));
    s->saturation_sign = 0;
}

/** @brief Servo pulses for the current deflections. @param s State. @param out Result. */
static void fin_pulses(const AtlasFinControl *s, AtlasFinControlOutput *out)
{
    const AtlasFinControlConfig *c = &s->config;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        out->deflection_deg[i] = s->deflection_deg[i];
        float us = c->servo_neutral_us[i] + c->servo_us_per_deg[i] * s->deflection_deg[i];
        if (us < c->min_pulse_us) us = c->min_pulse_us;
        if (us > c->max_pulse_us) us = c->max_pulse_us;
        out->pulse_us[i] = (uint16_t)lroundf(us);
    }
}

/** @brief Move every fin toward its target at the slew limit. @param s State.
 * @param target Targets, deg. @param dt_s Interval (<= 0 jumps). @return True if limited. */
static bool fin_slew(AtlasFinControl *s, const float target[ATLAS_FIN_COUNT], float dt_s)
{
    bool limited = false;
    const float step = s->config.slew_deg_per_s * dt_s;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        const float delta = target[i] - s->deflection_deg[i];
        if (dt_s > 0.0f && fabsf(delta) > step)
        {
            s->deflection_deg[i] += delta > 0.0f ? step : -step;
            limited = true;
        }
        else s->deflection_deg[i] = target[i];
    }
    return limited;
}

/** @brief One control step. @param s State. @param in Inputs. @param out Result. */
void AtlasFinControl_Step(AtlasFinControl *s, const AtlasFinControlInput *in, AtlasFinControlOutput *out)
{
    memset(out, 0, sizeof(*out));
    if (!s->configured) { out->state = ATLAS_FIN_CONTROL_NOT_CONFIGURED; return; }
    const AtlasFinControlConfig *c = &s->config;
    const bool dt_ok = in->dt_s > 0.0f && in->dt_s <= 0.1f;
    const float dt = dt_ok ? in->dt_s : 0.0f;
    float target[ATLAS_FIN_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};

    if (!in->enable) out->state = ATLAS_FIN_CONTROL_OFF;
    else if (!dt_ok || !in->rate_valid || !in->airspeed_valid || !in->altitude_valid ||
             !isfinite(in->roll_rate_rad_s) || !isfinite(in->airspeed_m_s) || !isfinite(in->altitude_msl_m))
        out->state = ATLAS_FIN_CONTROL_INVALID_INPUT;
    else if (in->airspeed_m_s < c->min_airspeed_m_s) out->state = ATLAS_FIN_CONTROL_LOW_AIRSPEED;
    else out->state = ATLAS_FIN_CONTROL_ACTIVE;

    if (out->state != ATLAS_FIN_CONTROL_ACTIVE)
    {
        AtlasRollController_Reset(&s->roll);
        s->saturation_sign = 0;
        out->rate_limited = fin_slew(s, target, dt);
        fin_pulses(s, out);
        return;
    }

    AtlasFinModel_At(&s->model, in->airspeed_m_s, in->altitude_msl_m);
    out->airspeed_clamped = s->model.airspeed_clamped;
    out->altitude_clamped = s->model.altitude_clamped;
    (void)AtlasRollController_Step(&s->roll, in->roll_rate_rad_s, 0.0f, dt, s->saturation_sign, &out->requested);
    out->integrator_rad_s2 = s->roll.integrator_rad_s2;

    /* Allocation: roll only, a quarter of the moment on each fin. */
    const float per_fin = out->requested.moment_n_m[1] / (float)ATLAS_FIN_COUNT;
    bool saturated = false;
    const float d = AtlasFinModel_DeflectionForRoll(&s->model, per_fin, c->max_deflection_deg, &saturated);
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i) target[i] = d;
    out->rate_limited = fin_slew(s, target, dt);
    out->saturated = saturated;

    /* What the fins actually do, from the same model: feeds anti-windup and the log. */
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
        out->roll_moment_n_m += AtlasFinModel_Load(&s->model, ATLAS_FIN_MY, s->deflection_deg[i]);
    AtlasFinModel_Loads(&s->model, s->deflection_deg[0], out->fin_loads);
    s->saturation_sign = saturated ?
        (out->requested.moment_n_m[1] > 0.0f ? 1 : (out->requested.moment_n_m[1] < 0.0f ? -1 : 0)) : 0;
    fin_pulses(s, out);
}

/** @brief Command a fixed deflection on every fin. @param s State.
 * @param deflection_deg Deflection. @param out Result. */
void AtlasFinControl_Hold(AtlasFinControl *s, float deflection_deg, AtlasFinControlOutput *out)
{
    memset(out, 0, sizeof(*out));
    if (!s->configured) { out->state = ATLAS_FIN_CONTROL_NOT_CONFIGURED; return; }
    const float m = s->config.max_deflection_deg;
    if (!isfinite(deflection_deg)) deflection_deg = 0.0f;
    if (deflection_deg > m) deflection_deg = m;
    if (deflection_deg < -m) deflection_deg = -m;
    AtlasRollController_Reset(&s->roll);
    s->saturation_sign = 0;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i) s->deflection_deg[i] = deflection_deg;
    out->state = ATLAS_FIN_CONTROL_OFF;
    fin_pulses(s, out);
}
