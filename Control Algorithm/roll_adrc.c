#include "roll_adrc.h"
#include "atlas_fin_control.h"
#include <math.h>
#include <string.h>

/* Frames. Firmware (eskf.h): body X nose, world NED. Law (atlas_state_estimate.h): body Y nose,
 * world ENU. Both changes are the rotation P = 180 deg about (1,1,0)/sqrt2, so q' = qP q qP and
 * a vector about the nose keeps its value: roll rate, roll error and roll moment have the same
 * sign in both (right-hand about the nose).
 * Servo sign. The law's positive (CFD) deflection gives a negative roll moment. A channel with
 * direction +1 makes positive roll with a longer pulse, so pulse = 1520 - 10 us/deg * direction
 * * deflection, and the reported horn angle is direction * (-deflection). */
enum { LAW_PERIOD_US = 10000 };
static const float US_PER_RAD = 500.0f / ROLL_SERVO_LIMIT;

static AtlasFinControl fins;
static RollChannel channel[ROLL_CHANNELS];
static bool configured, stepped, tracking, hold_angle;
static uint32_t pending_us, worst_cycles;
static float applied_nm;

/* Compute time of a law step from the core cycle counter (target only). */
#ifdef __arm__
#include "stm32h7xx.h"
static void cycles_start(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U; /* Unlock DWT writes on the Cortex-M7. */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
static uint32_t cycles(void) { return DWT->CYCCNT; }
uint32_t roll_adrc_worst_us(void) { return worst_cycles / (SystemCoreClock / 1000000U); }
/* Microseconds since this sample's IMU edge (TIM2 is the firmware's 1 MHz capture timebase). */
static uint32_t sample_age_us(uint32_t stamp_us) { return TIM2->CNT - stamp_us; }
#else
static void cycles_start(void) {}
static uint32_t cycles(void) { return 0; }
uint32_t roll_adrc_worst_us(void) { return 0; }
static uint32_t sample_age_us(uint32_t stamp_us) { (void)stamp_us; return 0; }
#endif
static uint32_t gap_limit_us = 1500u;
void roll_adrc_ride_through(bool enabled) { gap_limit_us = enabled ? 20000u : 1500u; }
static float rate_sum, deadband_rad_s, rate_gain = 1.0f;
static uint32_t rate_count;
void roll_adrc_rate_gain(float factor) {
    rate_gain = isfinite(factor) ? fminf(100.0f, fmaxf(0.1f, factor)) : 1.0f;
}
static const RollController *owner;
bool roll_adrc_owns(const RollController *c) { return c && c == owner; }
static bool pad_known = true;
static float pad_msl;
void roll_adrc_pad_msl(bool known, float pad_msl_m) {
    pad_known = known && isfinite(pad_msl_m);
    pad_msl = pad_known ? pad_msl_m : 0.0f;
}
static bool fixed_on;
static float fixed_rad_s;
void roll_adrc_rate_fixed(bool enabled, float rad_s) {
    fixed_on = enabled && isfinite(rad_s);
    fixed_rad_s = fixed_on ? fminf(20.0f, fmaxf(-20.0f, rad_s)) : 0.0f;
}
static float output_gain = 1.0f, cap_deg;
void roll_adrc_output_gain(float factor) {
    output_gain = isfinite(factor) ? fminf(10.0f, fmaxf(1.0f, factor)) : 1.0f;
    if (configured) fins.config.max_deflection_deg = fminf(cap_deg / output_gain, AtlasFinModel_MaxDeflection());
}
void roll_adrc_rate_deadband(float rad_s) {
    deadband_rad_s = (isfinite(rad_s) && rad_s > 0.0f) ? fminf(rad_s, 0.5f) : 0.0f;
}

float roll_adrc_moment(void) { return applied_nm; }

static void to_law_frame(const float q[4], float out[4]) {
    static const float p[4] = {0.0f, 0.70710678f, 0.70710678f, 0.0f};
    float t[4];
    eskf_multiply(p, q, t);
    eskf_multiply(t, p, out);
}
static void neutral(RollController *c, uint32_t reason) {
    RollOutput *o = &c->output;
    roll_neutral(c, reason);
    o->error_rad = o->rate_rad_s = o->roll_rad = o->acceleration_rad_s2 = o->moment_nm = 0.0f;
    o->model_result = (reason & ROLL_INHIBIT_MODEL) ? ROLL_MODEL_DOMAIN : ROLL_MODEL_NOT_READY;
    if (configured) AtlasFinControl_Reset(&fins);
    stepped = tracking = false;
    pending_us = 0;
    applied_nm = 0.0f;
    rate_sum = 0.0f; rate_count = 0;
}
void roll_adrc_init(RollController *c, const RollConfig *cfg, bool closed_loop, bool angle_hold) {
    roll_init(c, cfg);
    AtlasFinControlConfig f;
    AtlasFinControl_DefaultConfig(&f); /* Test-flight defaults: roll only, stop the roll. */
    hold_angle = angle_hold;
    if (angle_hold) f.law.roll_mode = ATLAS_ROLL_ANGLE_HOLD;
    f.law.use_disturbance = closed_loop;
    cycles_start();
    worst_cycles = 0;
    gap_limit_us = 1500u;
    deadband_rad_s = 0.0f;
    rate_gain = 1.0f;
    output_gain = 1.0f;
    fixed_on = false; fixed_rad_s = 0.0f;
    owner = c;
    pad_known = true; pad_msl = 0.0f;
    rate_sum = 0.0f; rate_count = 0;
    configured = roll_config_valid(cfg);
    if (configured) {
        f.law.inertia_kg_m2[1] = cfg->inertia_dry;
        f.moment_weight[1] = 1.0f / cfg->inertia_dry;
        cap_deg = cfg->fin_limit_rad / ROLL_DEG;
        f.max_deflection_deg = fminf(cap_deg, AtlasFinModel_MaxDeflection());
        f.slew_deg_per_s = cfg->slew_rad_s / ROLL_DEG;
        for (unsigned i = 0; i < ROLL_CHANNELS; i++) {
            channel[i] = cfg->channel[i];
            f.servo_neutral_us[i] = (float)ROLL_NEUTRAL_US + US_PER_RAD * channel[i].trim_rad;
            f.servo_us_per_deg[i] = -(float)channel[i].direction * channel[i].linkage * US_PER_RAD * ROLL_DEG;
        }
        configured = AtlasFinControl_Init(&fins, &f);
    }
    stepped = tracking = false;
    pending_us = 0;
    applied_nm = 0.0f;
}
void roll_adrc_step(RollController *c, const RollInput *u) {
    if (!c || !u) return;
    RollOutput *o = &c->output;
    uint32_t elapsed = u->time_us - c->previous_us;
    bool timing = c->have_time && elapsed >= 500u && elapsed <= gap_limit_us;
    c->previous_us = u->time_us; c->have_time = true;

    /* Same permissions as roll_step(). */
    uint32_t inhibit = 0;
    bool valid = u->valid && isfinite(u->gyro_x_rad_s);
    float n = 0.0f, q[4];
    for (unsigned i = 0; i < 3; i++)
        valid = valid && isfinite(u->state.p[i]) && isfinite(u->state.v[i]) && isfinite(u->state.bg[i]);
    for (unsigned i = 0; i < 4; i++) { valid = valid && isfinite(u->state.q[i]); n += u->state.q[i] * u->state.q[i]; }
    valid = valid && isfinite(n) && n >= 1.0e-12f;
    if (!valid) inhibit |= ROLL_INHIBIT_ESTIMATE;
    if (!timing) inhibit |= ROLL_INHIBIT_TIME;
    if (!configured || c != owner) inhibit |= ROLL_INHIBIT_CONFIG;
    if (!pad_known) inhibit |= ROLL_INHIBIT_MODEL;
    if (!c->have_reference) inhibit |= ROLL_INHIBIT_REFERENCE;
    if (u->use_flight_phase) o->phase = u->flight_phase;
    if (u->terminate) o->phase = ROLL_APOGEE_DESCENT;
    float speed = valid ? hypotf(hypotf(u->state.v[0], u->state.v[1]), u->state.v[2]) : 0.0f;
    if (!valid || !isfinite(speed) || o->phase != ROLL_COAST || speed < 20.0f || speed > 320.0f ||
        u->state.p[2] > 0.0f || u->state.p[2] < -2200.0f || u->state.v[2] >= -5.0f) inhibit |= ROLL_INHIBIT_ENVELOPE;
    o->altitude_input_m = valid ? fminf(2200.0f, fmaxf(0.0f, -u->state.p[2])) : 0.0f;
    o->speed_input_m_s = valid ? fminf(320.0f, fmaxf(20.0f, speed)) : 0.0f;
    if (inhibit) { neutral(c, inhibit); return; }

    pending_us += elapsed;
    rate_sum += u->gyro_x_rad_s - u->state.bg[0]; /* Every sample counts toward the law's rate. */
    rate_count++;
    if (stepped && pending_us < LAW_PERIOD_US - 500u) return; /* Hold the last command. */
    /* Do not add the law step to a sample whose loop is already running late (estimator update,
     * reports): wait for a lighter one, at most 3 ms. The step uses the time actually elapsed. */
    if (stepped && pending_us < LAW_PERIOD_US + 3000u && sample_age_us(u->time_us) > 700u) return;
    uint32_t began = cycles();
    float dt = (float)pending_us * 1.0e-6f;
    pending_us = 0;
    n = 1.0f / sqrtf(n);
    for (unsigned i = 0; i < 4; i++) q[i] = u->state.q[i] * n;

    AtlasStateEstimate est;
    memset(&est, 0, sizeof est);
    est.timestamp_us = u->time_us;
    to_law_frame(q, est.attitude_body_to_enu);
    float rate = rate_sum / (float)rate_count; /* Mean over the samples since the previous law step. */
    rate_sum = 0.0f; rate_count = 0;
    float used = rate;
    if (deadband_rad_s > 0.0f)
        used = rate > deadband_rad_s ? rate - deadband_rad_s : (rate < -deadband_rad_s ? rate + deadband_rad_s : 0.0f);
    used *= rate_gain; /* Bench only: a hand roll stands in for a flight-size spin. */
    if (fixed_on) used = fixed_rad_s; /* Bench only: constant input, gyro ignored. */
    est.body_rate_rad_s[1] = used; /* Roll only: the other rates do not enter a roll-only law. */
    est.airspeed_m_s = speed;
    est.altitude_msl_m = pad_msl - u->state.p[2];
    est.airspeed_std_m_s = 1.0f; /* Scenario values: exact. */
    est.tilt_std_rad = 0.01f;
    est.valid = ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE;

    /* Stop first, then hold: the reference is used once the roll rate is below the law's
     * capture rate, as in flight; from then on it follows the caller's reference. */
    if (!tracking && fabsf(rate) <= fins.config.law.roll_capture_rad_s) tracking = true;
    if (!hold_angle) tracking = false; /* Stop-the-roll law: no angle reference. */
    if (tracking) {
        float r[4];
        to_law_frame(c->reference, r);
        fins.law.roll_ref_enu[0] = 1.0f - 2.0f * (r[2] * r[2] + r[3] * r[3]);
        fins.law.roll_ref_enu[1] = 2.0f * (r[1] * r[2] + r[0] * r[3]);
        fins.law.roll_ref_enu[2] = 2.0f * (r[1] * r[3] - r[0] * r[2]);
    }
    fins.law.have_roll_ref = tracking;

    AtlasFinControlOutput out;
    AtlasFinControl_Step(&fins, &est, dt, true, &out);
    if (out.state != ATLAS_FIN_CONTROL_ACTIVE) {
        neutral(c, out.state == ATLAS_FIN_CONTROL_LOW_AIRSPEED ? ROLL_INHIBIT_MODEL :
                   out.state == ATLAS_FIN_CONTROL_NOT_CONFIGURED ? ROLL_INHIBIT_CONFIG : ROLL_INHIBIT_ESTIMATE);
        return;
    }
    stepped = true;
    applied_nm = out.achieved.moment_n_m[1];
    float mean = 0.0f;
    for (unsigned i = 0; i < ROLL_CHANNELS; i++) {
        mean += 0.25f * out.deflection_deg[i];
        float horn = -(float)channel[i].direction * channel[i].linkage * out.deflection_deg[i] * ROLL_DEG + channel[i].trim_rad;
        if (output_gain > 1.0f) { /* Demonstration: the servo shows the command magnified. */
            horn = -(float)channel[i].direction * channel[i].linkage * output_gain * out.deflection_deg[i] * ROLL_DEG + channel[i].trim_rad;
            float pulse = fminf(2000.0f, fmaxf(1000.0f, (float)ROLL_NEUTRAL_US + US_PER_RAD * horn));
            o->pwm_us[i] = (uint16_t)(pulse + 0.5f);
        } else o->pwm_us[i] = out.pulse_us[i];
        o->raw[i] = o->clamped[i] = o->servo[i] = horn;
    }
    o->inhibit = 0;
    o->active = true;
    o->saturated = out.saturated;
    o->model_result = (out.saturated || out.airspeed_clamped || out.altitude_clamped) ? ROLL_MODEL_LIMITED : ROLL_MODEL_OK;
    o->roll_rad = roll_euler(q);
    o->error_rad = out.law.roll_error_rad;
    /* Stop-the-roll law: report the angle to the reference for display; the law does not use it. */
    if (!hold_angle && !roll_error(q, c->reference, &o->error_rad)) o->error_rad = 0.0f;
    o->rate_rad_s = rate;
    o->inertia = fins.config.law.inertia_kg_m2[1];
    o->moment_nm = out.law.requested.moment_n_m[1];
    o->acceleration_rad_s2 = o->moment_nm / o->inertia;
    o->fin_rad = -mean * ROLL_DEG; /* Positive makes positive roll, as roll_step() reports it. */
    c->integral = out.law.disturbance_rad_s2[1]; /* Reported in the integral field: observer z2, rad/s^2. */
    uint32_t spent = cycles() - began;
    if (spent > worst_cycles) worst_cycles = spent;
}
