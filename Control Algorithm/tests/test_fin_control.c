/**
 * @file test_fin_control.c
 * @brief Host tests for the CFD fin model, roll PID, fin allocation, the state-estimate
 *        contract and the sensor-direct stand-in.
 * Major functions: main runs the model-vs-equation check, symmetry, inverse round trip,
 * sign chain, gating, closed-loop roll simulations (inertia, speed and servo-lag spread),
 * stand-in calibration and the bench ground-test chain (prints the expected deflections).
 */
#define ATLAS_FIN_MODEL_CHECKS 1
#include "atlas_fin_model.c" /* Reaches fin_poly() and the generated reference values. */
#include "atlas_fin_control.h"
#include "atlas_state_stand_in.h"
#include <stdio.h>

static int failures;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, msg); ++failures; } } while (0)

/** @brief The float model reproduces the equation text (double) at the generated check points. */
static void model_matches_equations(void)
{
    for (unsigned i = 0U; i < ATLAS_FIN_MODEL_CHECK_COUNT; ++i)
    {
        const AtlasFinModelCheck *k = &atlas_fin_model_checks[i];
        AtlasFinModelPoint p;
        AtlasFinModel_At(&p, k->v_m_s, k->h_m);
        for (unsigned l = 0U; l < (unsigned)ATLAS_FIN_LOAD_COUNT; ++l)
        {
            const double got = fin_poly(&p, (AtlasFinLoad)l, k->d_deg);
            const double tol = 2e-3 + 1e-5 * fabs(k->load[l]);
            if (fabs(got - k->load[l]) > tol)
            {
                printf("  point %u load %u: %.6f vs %.6f\n", i, l, got, k->load[l]);
                CHECK(0, "model differs from the CFD equations");
            }
        }
    }
}

/** @brief Odd loads are antisymmetric and zero at 0 deg; even loads symmetric; continuous at 1 deg. */
static void model_symmetry(void)
{
    AtlasFinModelPoint p;
    AtlasFinModel_At(&p, 220.0f, 900.0f);
    CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MY, 0.0f) == 0.0f, "My(0) = 0");
    CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_FZ, 0.0f) == 0.0f, "Fz(0) = 0");
    for (float d = 0.25f; d <= 30.0f; d += 1.75f)
    {
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MY, -d) == -AtlasFinModel_Load(&p, ATLAS_FIN_MY, d), "My odd");
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MX, -d) == -AtlasFinModel_Load(&p, ATLAS_FIN_MX, d), "Mx odd");
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_FY, -d) == AtlasFinModel_Load(&p, ATLAS_FIN_FY, d), "Fy even");
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MY, d) < 0.0f, "positive deflection gives negative roll moment");
    }
    const float below = AtlasFinModel_Load(&p, ATLAS_FIN_MY, 0.99999f), at = AtlasFinModel_Load(&p, ATLAS_FIN_MY, 1.0f);
    CHECK(fabsf(below - at) < 1e-3f, "continuous at the first sampled deflection");
    AtlasFinModel_At(&p, 20.0f, 3000.0f);
    CHECK(p.airspeed_clamped && p.altitude_clamped && p.airspeed_m_s == 50.0f && p.altitude_m == 1400.0f, "clamped");
    AtlasFinModel_At(&p, NAN, 500.0f);
    CHECK(p.airspeed_clamped && p.airspeed_m_s == 50.0f, "NaN airspeed clamped");
}

/** @brief Moment -> deflection -> moment over the flight envelope. */
static void inverse_round_trip(void)
{
    static const float ds[] = {0.3f, 1.5f, 4.0f, 9.0f, 14.0f, -2.0f, -11.0f};
    float worst = 0.0f;
    for (float v = 60.0f; v <= 330.0f; v += 30.0f)
        for (float h = 100.0f; h <= 1400.0f; h += 650.0f)
        {
            AtlasFinModelPoint p;
            AtlasFinModel_At(&p, v, h);
            for (unsigned i = 0U; i < sizeof(ds) / sizeof(ds[0]); ++i)
            {
                bool sat = true;
                const float m = AtlasFinModel_Load(&p, ATLAS_FIN_MY, ds[i]);
                const float d = AtlasFinModel_DeflectionForRoll(&p, m, 20.0f, &sat);
                if (fabsf(d - ds[i]) > worst) worst = fabsf(d - ds[i]);
                CHECK(!sat, "round trip not saturated");
            }
            bool sat = false;
            CHECK(AtlasFinModel_DeflectionForRoll(&p, -1000.0f, 12.0f, &sat) == 12.0f && sat, "saturates positive");
            CHECK(AtlasFinModel_DeflectionForRoll(&p, 1000.0f, 12.0f, &sat) == -12.0f && sat, "saturates negative");
            CHECK(AtlasFinModel_DeflectionForRoll(&p, 0.0f, 12.0f, &sat) == 0.0f && !sat, "zero moment");
        }
    printf("inverse round trip worst error %.5f deg\n", worst);
    CHECK(worst < 0.01f, "inverse accurate to 0.01 deg");
}

/** @brief Default controller with every input valid. @param s State. @param in Inputs. */
static void setup(AtlasFinControl *s, AtlasFinControlInput *in, float rate, float v)
{
    AtlasFinControlConfig c;
    AtlasFinControl_DefaultConfig(&c);
    c.servo_us_per_deg[1] = -10.0f; /* One servo mounted the other way round. */
    CHECK(AtlasFinControl_Init(s, &c), "init");
    *in = (AtlasFinControlInput){rate, v, 1000.0f, 0.01f, true, true, true, true};
}

/** @brief Counterclockwise spin (+rate) -> clockwise moment -> positive deflection; servo map. */
static void sign_chain_and_gating(void)
{
    AtlasFinControl s;
    AtlasFinControlInput in;
    AtlasFinControlOutput out;
    setup(&s, &in, 3.0f, 200.0f);
    for (int i = 0; i < 10; ++i) AtlasFinControl_Step(&s, &in, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_ACTIVE, "active");
    CHECK(out.requested.moment_n_m[1] < 0.0f, "positive rate asks for a negative roll moment");
    CHECK(out.deflection_deg[0] > 0.0f && out.deflection_deg[0] == out.deflection_deg[3], "all fins equal, positive");
    CHECK(out.roll_moment_n_m < 0.0f, "produced moment opposes the spin");
    CHECK(out.pulse_us[0] > 1500U && out.pulse_us[1] < 1500U, "servo direction applied");
    CHECK(out.requested.moment_n_m[0] == 0.0f && out.requested.force_n[1] == 0.0f, "roll only");
    CHECK(out.fin_loads[ATLAS_FIN_FZ] > 0.0f, "positive deflection: lift toward +z");

    in.airspeed_m_s = 40.0f;
    for (int i = 0; i < 20; ++i) AtlasFinControl_Step(&s, &in, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_LOW_AIRSPEED && out.deflection_deg[0] == 0.0f, "low airspeed: fins to 0");
    CHECK(s.roll.integrator_rad_s2 == 0.0f, "PID reset when not active");
    in.airspeed_m_s = 200.0f;
    in.rate_valid = false;
    AtlasFinControl_Step(&s, &in, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_INVALID_INPUT, "invalid rate");
    in.rate_valid = true;
    in.enable = false;
    AtlasFinControl_Step(&s, &in, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_OFF && out.pulse_us[2] == 1500U, "disabled: neutral");

    in.enable = true;
    in.roll_rate_rad_s = 100.0f; /* Far beyond authority. */
    AtlasFinControl_Step(&s, &in, &out);
    CHECK(out.rate_limited && fabsf(out.deflection_deg[0] - 4.0f) < 1e-4f, "slew: 400 deg/s x 10 ms");
    for (int i = 0; i < 50; ++i) AtlasFinControl_Step(&s, &in, &out);
    CHECK(out.saturated && out.deflection_deg[0] == 10.0f, "saturates at max deflection");
    const float held = s.roll.integrator_rad_s2;
    AtlasFinControl_Step(&s, &in, &out);
    CHECK(s.roll.integrator_rad_s2 == held, "anti-windup holds the integrator while saturated");

    AtlasFinControl_Hold(&s, 5.0f, &out);
    CHECK(out.deflection_deg[2] == 5.0f && out.pulse_us[0] == 1550U && out.pulse_us[1] == 1450U, "fixed hold");
    AtlasFinControl_Hold(&s, 50.0f, &out);
    CHECK(out.deflection_deg[0] == 10.0f, "hold clamped");

    AtlasFinControlConfig bad;
    AtlasFinControl_DefaultConfig(&bad);
    bad.max_deflection_deg = 35.0f;
    CHECK(!AtlasFinControl_Init(&s, &bad), "deflection beyond the CFD range rejected");
    AtlasFinControl_DefaultConfig(&bad);
    bad.min_airspeed_m_s = 30.0f;
    CHECK(!AtlasFinControl_Init(&s, &bad), "airspeed below the CFD range rejected");
}

/** @brief Closed-loop roll: I p' = sum fin My + disturbance, first-order servo lag, one-step delay.
 * @param inertia True roll inertia. @param v Airspeed. @param lag_s Servo time constant.
 * @param p0 Initial roll rate. @param torque Constant disturbance torque (fin cant), N m.
 * @return Roll rate after 3 s. */
static float roll_sim(float inertia, float v, float lag_s, float p0, float torque)
{
    AtlasFinControl s;
    AtlasFinControlInput in;
    AtlasFinControlOutput out;
    setup(&s, &in, p0, v);
    AtlasFinModelPoint plant;
    AtlasFinModel_At(&plant, v, 1000.0f);
    float p = p0, servo = 0.0f, command = 0.0f, peak_after = 0.0f;
    const float dt = 0.001f;
    for (int ms = 0; ms < 3000; ++ms)
    {
        if (ms % 10 == 0)
        {
            in.roll_rate_rad_s = p;
            AtlasFinControl_Step(&s, &in, &out);
            command = out.deflection_deg[0]; /* Applied from the next millisecond on (delay). */
        }
        servo += (command - servo) * (1.0f - expf(-dt / lag_s));
        const float moment = 4.0f * AtlasFinModel_Load(&plant, ATLAS_FIN_MY, servo) + torque;
        p += moment / inertia * dt;
        if (ms > 2500 && fabsf(p) > peak_after) peak_after = fabsf(p);
    }
    CHECK(peak_after < 0.1f, "settled (no sustained oscillation) in the last 0.5 s");
    return p;
}

/** @brief Stops the roll over the envelope and against inertia and servo-lag errors. */
static void closed_loop(void)
{
    static const struct { float inertia, v, lag, p0, torque; } cases[] = {
        {0.08f, 200.0f, 0.03f, 6.0f, 0.3f},   /* Nominal: 1 rev/s spin, fin-cant torque. */
        {0.08f, 80.0f, 0.03f, 3.0f, 0.05f},   /* Slow, little authority. */
        {0.08f, 320.0f, 0.03f, -6.0f, -0.5f}, /* Fast, opposite spin. */
        {0.04f, 250.0f, 0.03f, 6.0f, 0.3f},   /* Inertia half the estimate (loop gain doubles). */
        {0.16f, 250.0f, 0.03f, 6.0f, 0.3f},   /* Inertia twice the estimate. */
        {0.08f, 250.0f, 0.06f, 6.0f, 0.3f},   /* Slow servo. */
    };
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        const float p = roll_sim(cases[i].inertia, cases[i].v, cases[i].lag, cases[i].p0, cases[i].torque);
        printf("roll sim %u: I %.2f V %.0f lag %.2f: %.2f -> %.4f rad/s\n", i, cases[i].inertia, cases[i].v,
               cases[i].lag, cases[i].p0, p);
        CHECK(fabsf(p) < 0.05f, "roll stopped within 3 s");
    }
}

/** @brief Stand-in: still calibration with the board on its side, roll rate along the nose,
 * pressure altitude, airspeed validity, and the state -> controller input mapping. */
static void stand_in_and_contract(void)
{
    AtlasStandInCalibration c;
    AtlasStandIn_Reset(&c);
    const float up[3] = {-1.0f, 0.0f, 0.0f}; /* Nose along IMU -X. */
    const float bias[3] = {0.5f, -0.3f, 0.2f};
    const float moving[3] = {20.0f, 0.0f, 0.0f};
    CHECK(!AtlasStandIn_Calibrate(&c, up, moving, 1.0f / 480.0f), "moving sample ignored");
    for (int i = 0; i < 480; ++i) (void)AtlasStandIn_Calibrate(&c, up, bias, 1.0f / 480.0f);
    CHECK(!AtlasStandIn_Ready(&c), "not ready after 1 s");
    for (int i = 0; i < 1440; ++i) (void)AtlasStandIn_Calibrate(&c, up, bias, 1.0f / 480.0f);
    CHECK(AtlasStandIn_Ready(&c), "ready after 2 s still");
    const float spin[3] = {bias[0] - 30.0f, bias[1], bias[2]}; /* +30 deg/s about the nose. */
    AtlasStateEstimate s;
    AtlasStandIn_Estimate(&c, spin, 101325.0f, 100.0f, 1234U, &s);
    CHECK((s.valid & (ATLAS_STATE_ROLL_RATE | ATLAS_STATE_ALTITUDE | ATLAS_STATE_AIRSPEED)) ==
          (ATLAS_STATE_ROLL_RATE | ATLAS_STATE_ALTITUDE | ATLAS_STATE_AIRSPEED), "stand-in valid bits");
    CHECK((s.valid & (ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_VELOCITY)) == 0U, "rest left to the EKF");
    CHECK(fabsf(s.body_rate_rad_s[1] - 0.5235988f) < 1e-3f, "roll rate along the nose, bias removed");
    CHECK(fabsf(s.altitude_msl_m) < 0.5f && s.timestamp_us == 1234U, "sea-level pressure altitude");
    AtlasStandIn_Estimate(&c, spin, 89875.0f, -1.0f, 0U, &s);
    CHECK(fabsf(s.altitude_msl_m - 1000.0f) < 5.0f, "ISA 1000 m");
    CHECK((s.valid & ATLAS_STATE_AIRSPEED) == 0U, "negative airspeed = unknown");
    AtlasFinControlInput in;
    AtlasFinControl_InputFromState(&s, 0.01f, true, &in);
    CHECK(in.rate_valid && in.altitude_valid && !in.airspeed_valid && in.enable && in.dt_s == 0.01f, "input from state");
    AtlasStandInCalibration none;
    AtlasStandIn_Reset(&none);
    AtlasStandIn_Estimate(&none, spin, 0.0f, 100.0f, 0U, &s);
    CHECK((s.valid & (ATLAS_STATE_ROLL_RATE | ATLAS_STATE_ALTITUDE)) == 0U, "uncalibrated: no roll rate; no pressure: no altitude");
}

/** @brief Bench ground test as flashed (Ki = 0, 100 m/s, 300 m): spinning the rocket by hand
 * counterclockwise from above gives positive deflections that grow with the spin rate. */
static void ground_test_chain(void)
{
    static const float rates_dps[] = {10.0f, 30.0f, 60.0f, 90.0f, 180.0f};
    printf("ground test (100 m/s, Ki 0): spin deg/s -> deflection deg:");
    float last = 0.0f;
    for (unsigned i = 0U; i < sizeof(rates_dps) / sizeof(rates_dps[0]); ++i)
    {
        AtlasFinControlConfig c;
        AtlasFinControl_DefaultConfig(&c);
        c.roll.ki_per_s2 = 0.0f;
        AtlasFinControl s;
        CHECK(AtlasFinControl_Init(&s, &c), "init");
        AtlasFinControlInput in = {rates_dps[i] * 0.017453293f, 100.0f, 300.0f, 0.01f, true, true, true, true};
        AtlasFinControlOutput out;
        for (int k = 0; k < 20; ++k) AtlasFinControl_Step(&s, &in, &out);
        printf(" %.0f->%.2f", rates_dps[i], out.deflection_deg[0]);
        CHECK(out.deflection_deg[0] > last || out.deflection_deg[0] == 10.0f, "deflection grows with the spin");
        CHECK(s.roll.integrator_rad_s2 == 0.0f, "no integrator on the bench");
        last = out.deflection_deg[0];
    }
    printf("\n");
}

/** @brief Runs every case. @return Process exit status. */
int main(void)
{
    model_matches_equations();
    model_symmetry();
    inverse_round_trip();
    sign_chain_and_gating();
    closed_loop();
    stand_in_and_contract();
    ground_test_chain();
    if (failures == 0) printf("fin control tests passed\n");
    return failures == 0 ? 0 : 1;
}
