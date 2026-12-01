#include "hil.h"
#include "cfd.h"
#include "runtime.h"
#include "pyro_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

/* 1: the HIL session runs the attitude + ADRC law with CFD allocation (roll_adrc.h) instead of
 * roll_step(), and the synthetic source becomes a closed-loop roll plant. Flight is unchanged. */
#ifndef ATLAS_HIL_ADRC
#define ATLAS_HIL_ADRC 0
#endif
#if ATLAS_HIL_ADRC
#include "roll_adrc.h"
#endif

typedef struct {
    uint32_t session, until_ms, reference_generation, scenario_generation;
    int32_t speed_mm_s, altitude_mm, limit_mdeg, direction[4];
    unsigned source, stop_reason;
    bool enabled, ready;
    HilSource sensor_source;
    HilCondition condition;
    HilProfile profile;
    int32_t param1_mdeg, param2_ms, param3_mdeg_s, base_mdeg;
    int32_t disturbance_mnm; /* ADRC plant, HOLD profile only: constant roll torque. */
} HilSettings;
static HilSettings settings;
static RollController controller;
static bool running, interlocked, have_base, have_step_us;
static uint32_t applied_reference, applied_scenario, prev_step_us;
static uint64_t scenario_us;
static HilSource active_source;
static float base_q[4];
typedef struct {
    int32_t demand_mdeg, sensor_mdeg;
    bool sensor_valid;
    int32_t fault_active;
} HilTelemetry;
static HilTelemetry telemetry;
/* Session IDs are random, not ordered. Retain every successful START for the
 * boot instead of forgetting old leases as command reply caches rotate. A
 * bounded table fails closed when full; it never evicts a replay tombstone. */
static uint32_t used_sessions[32];
static unsigned used_count;

static float clampf(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }
#if ATLAS_HIL_ADRC
/* Closed-loop bench plant for the synthetic source: one roll axis, driven by the CFD moment of
 * the commanded fin deflections plus a constant disturbance torque. A HOLD scenario may start
 * spinning: param2 is the initial roll rate in 0.01 deg/s and the last field the disturbance
 * in mN m (both unused by HOLD otherwise). The reference is the angle where the spin stopped
 * plus the demanded profile. */
static struct { float phi_deg, rate_rad_s, hold_deg; bool captured; } plant;
/* Simulated plant: closed loop, stop then hold. Real IMU (hand motion): open loop, and the
 * test-flight law (stop the roll) unless the otherwise unused condition field is non-zero,
 * which selects stop-then-hold. */
static bool law_closed(const HilSettings *s) { return s->sensor_source==HIL_SOURCE_SYNTHETIC; }
/* Real-IMU condition field: 0 stop the roll, 1 stop then hold, 2 stop the roll on a fixed rate. */
static bool law_hold(const HilSettings *s) { return law_closed(s) || s->condition==HIL_COND_NOISE; }
/* Rate-only ride-through (real IMU + stop-the-roll law). That law uses only the roll rate, so a
 * late or missed sample, or the estimator dropping out, does not end the session: it carries
 * on with the gyro and the last gyro bias. No current gyro sample for RIDE_THROUGH_MS ends it. */
enum { RIDE_THROUGH_MS=50 };
static bool rate_only;
static uint32_t rate_tick,ridden;
static float turned_rad;
static void plant_reset(const HilSettings *s);
static void law_start(const HilSettings *s) {
    rate_only=!law_closed(s) && !law_hold(s);
    roll_adrc_ride_through(rate_only);
    /* The stop-the-roll law has no demanded angle, so in a rate-only HOLD scenario that field
     * sets the roll-rate dead zone instead, in mdeg/s (0 = none). */
    roll_adrc_rate_deadband(rate_only && s->profile==HIL_PROFILE_HOLD && s->param1_mdeg>0 ?
                            (float)s->param1_mdeg*(0.001f*ROLL_DEG) : 0.0f);
    /* Likewise its second field (unused by HOLD) is the roll-rate multiplier in hundredths:
     * 1000 makes the law see ten times the measured rate. 0 = 1x. */
    roll_adrc_rate_gain(rate_only && s->profile==HIL_PROFILE_HOLD && s->param2_ms>0 ?
                        (float)s->param2_ms*0.01f : 1.0f);
    /* And its last field (the plant's disturbance, unused with the real IMU) is the tab-angle
     * display magnification in hundredths: 300 drives the servos to three times the command. */
    roll_adrc_output_gain(rate_only && s->profile==HIL_PROFILE_HOLD && s->disturbance_mnm>0 ?
                          (float)s->disturbance_mnm*0.01f : 1.0f);
    /* Condition 2 with the real IMU: the law is given a fixed roll rate, the first field in
     * hundredths of a deg/s (signed), and the gyro, dead zone and rate multiplier are bypassed. */
    roll_adrc_rate_fixed(rate_only && s->profile==HIL_PROFILE_HOLD && s->condition==HIL_COND_SPIKES,
                         (float)s->param1_mdeg*(0.01f*ROLL_DEG));
    rate_tick=HAL_GetTick(); ridden=0; turned_rad=0.0f;
    plant_reset(s);
}
static RollConfig session_config;
static void plant_reset(const HilSettings *s) {
    plant.phi_deg=plant.hold_deg=0.0f; plant.captured=false;
    plant.rate_rad_s=s->profile==HIL_PROFILE_HOLD ? (float)s->param2_ms*(0.01f*ROLL_DEG) : 0.0f;
}
static void plant_step(const HilSettings *s,float dt) {
    float torque=roll_adrc_moment()+(float)s->disturbance_mnm*0.001f;
    plant.rate_rad_s+=dt*torque/session_config.inertia_dry;
    plant.phi_deg+=dt*plant.rate_rad_s/ROLL_DEG;
    if (plant.phi_deg>180.0f) plant.phi_deg-=360.0f;
    if (plant.phi_deg<=-180.0f) plant.phi_deg+=360.0f;
    if (!plant.captured && fabsf(plant.rate_rad_s)<=0.2f) { plant.captured=true; plant.hold_deg=plant.phi_deg; }
}
#endif
static void vertical_base(float q[4]) {
    float pitch[3] = {0.0f, ROLL_PI * 0.5f, 0.0f};
    eskf_exp(pitch, q);
}
static void rotate_roll(const float base[4], float angle_rad, float out[4]) {
    float rot[3] = {angle_rad, 0.0f, 0.0f}, r[4];
    eskf_exp(rot, r);
    eskf_multiply(base, r, out);
}
static float compute_demand_deg(const HilSettings *s, uint64_t t_us) {
    float t_s = (float)t_us * 1e-6f;
    float p1 = (float)s->param1_mdeg * 0.001f;
    switch (s->profile) {
    case HIL_PROFILE_HOLD:
        return clampf(p1, -90.0f, 90.0f);
    case HIL_PROFILE_STEP: {
        float base = (float)s->base_mdeg * 0.001f;
        float period = (float)s->param2_ms * 0.001f;
        if (period <= 0.0f) return clampf(base, -90.0f, 90.0f);
        float phase = fmodf(t_s, period) / period;
        return phase < 0.5f ? clampf(base, -90.0f, 90.0f) : clampf(base + p1, -90.0f, 90.0f);
    }
    case HIL_PROFILE_RAMP: {
        float rate = (float)s->param3_mdeg_s * 0.001f;
        if (fabsf(p1) < 1e-4f || rate <= 0.0f) return 0.0f;
        float half = fabsf(p1) / rate;
        float cycle = 2.0f * half;
        float in_cycle = fmodf(t_s, cycle);
        float frac = in_cycle <= half ? (in_cycle / half) : (2.0f - in_cycle / half);
        return clampf(p1 * frac, -90.0f, 90.0f);
    }
    case HIL_PROFILE_SINE: {
        float period = (float)s->param2_ms * 0.001f;
        if (period <= 0.0f) return 0.0f;
        return clampf(p1 * sinf(2.0f * ROLL_PI * t_s / period), -90.0f, 90.0f);
    }
    default:
        return 0.0f;
    }
}
static void compute_synthetic_sensor(HilCondition cond, uint64_t t_us,
                                     float *sensor_deg, float *gyro_x_rad_s,
                                     bool *valid, int32_t *fault_active) {
    static const float jitter_deg[16] = {
        0.8f, -1.4f, 1.9f, -0.5f, -1.7f, 1.1f, 0.4f, 1.5f,
        -0.9f, -0.4f, 1.3f, -1.8f, 0.7f, -1.1f, 1.6f, -0.7f
    };
    float t_s = (float)t_us * 1e-6f;
    float omega = 2.0f * ROLL_PI / 8.0f;
    float clean_deg = 10.0f * sinf(omega * t_s);
    float rate = (10.0f * ROLL_DEG) * omega * cosf(omega * t_s);
#if ATLAS_HIL_ADRC
    clean_deg = plant.phi_deg; rate = plant.rate_rad_s; /* The simulated airframe, not a fixed sine. */
#endif
    uint32_t slot_ms = (uint32_t)((t_us / 1000u) % 8000u);

    *sensor_deg = clean_deg;
    *gyro_x_rad_s = rate;
    *valid = true;
    *fault_active = 0;

    if ((cond == HIL_COND_DROPOUT || cond == HIL_COND_MIXED) &&
        slot_ms >= 3000u && slot_ms < 4200u) {
        *valid = false;
        *fault_active = 3;
        return;
    }
    if (cond == HIL_COND_NOISE || cond == HIL_COND_MIXED) {
        unsigned bucket = (unsigned)((t_us / 50000u) % 16u);
        *sensor_deg += jitter_deg[bucket];
        *fault_active = 1;
    }
    if (cond == HIL_COND_SPIKES || cond == HIL_COND_MIXED) {
        if (slot_ms >= 2000u && slot_ms < 2120u) {
            *sensor_deg += 24.0f;
            *fault_active = 2;
        } else if (slot_ms >= 6000u && slot_ms < 6120u) {
            *sensor_deg -= 20.0f;
            *fault_active = 2;
        }
    }
}

bool hil_enabled(void) {
    taskENTER_CRITICAL(); bool active=settings.enabled || running || interlocked; taskEXIT_CRITICAL(); return active;
}
static void end(unsigned reason) { settings.enabled=settings.ready=false; settings.stop_reason=reason; }
static bool scenario(int32_t speed,int32_t altitude) {
    return speed>=0 && speed<=320000 && altitude>=0 && altitude<=2200000;
}
static bool valid_scenario_args(const int32_t a[6]) {
    if (!a) return false;
    if (a[0]<HIL_SOURCE_IMU || a[0]>HIL_SOURCE_SYNTHETIC) return false;
    if (a[1]<HIL_COND_CLEAN || a[1]>HIL_COND_MIXED) return false;
    if (a[2]<HIL_PROFILE_HOLD || a[2]>HIL_PROFILE_SINE) return false;
    if (a[3]<-90000 || a[3]>90000) return false;
    if (a[4]<0 || a[4]>120000) return false;
    if ((a[2]==HIL_PROFILE_STEP || a[2]==HIL_PROFILE_SINE) && a[4]<1000) return false;
    if (a[2]==HIL_PROFILE_RAMP) return a[5]>=500 && a[5]<=180000;
    return a[5]>=-90000 && a[5]<=90000;
}
const char *hil_request(HilOperation op,uint32_t id,uint32_t value,const int32_t a[6],unsigned source) {
    const char *result="STATE";
    taskENTER_CRITICAL();
    uint32_t now=HAL_GetTick();
    if (op==HIL_STOP) { end(HIL_STOP_OPERATOR); result="OK"; }
    else if (current_phase()!=CALIBRATION) result="STATE";
    else if (op==HIL_START) {
        bool valid=id && id!=settings.session && a && scenario((int32_t)value,a[0]) && a[1]>0 && a[1]<=30000;
        for (unsigned i=0;i<used_count;i++) if (used_sessions[i]==id) valid=false;
        for (unsigned i=0;valid && i<4;i++) valid=a[i+2]==1 || a[i+2]==-1;
        if (settings.enabled || running || interlocked) result="HIL_ACTIVE";
        else if (!valid) result="RANGE";
        else if (used_count==sizeof used_sessions/sizeof *used_sessions) result="HIL_SESSION_LIMIT";
        else if (!pyro_hil_inhibit(true)) result="DISARM_FIRST";
        else {
            used_sessions[used_count++]=id;
            interlocked=true;
            settings=(HilSettings){.session=id,.until_ms=now+HIL_LEASE_MS,.enabled=true,
                .speed_mm_s=(int32_t)value,.altitude_mm=a[0],.limit_mdeg=a[1],.source=source};
            for (unsigned i=0;i<4;i++) settings.direction[i]=a[i+2];
            telemetry=(HilTelemetry){0};
            result="QUEUED";
        }
    } else if (!settings.enabled || value!=settings.session || source!=settings.source) result="HIL_SESSION";
    else if ((int32_t)(now-settings.until_ms)>=0) { end(HIL_STOP_TIMEOUT); result="HIL_EXPIRED"; }
    else if (op==HIL_SET && (!a || !scenario(a[0],a[1]))) result="RANGE";
    else if (op==HIL_SCENARIO && !valid_scenario_args(a)) result="RANGE";
    else if (op==HIL_SET || op==HIL_REFERENCE || op==HIL_KEEPALIVE || op==HIL_SCENARIO) {
        if (op==HIL_SET) { settings.speed_mm_s=a[0]; settings.altitude_mm=a[1]; }
        if (op==HIL_REFERENCE) settings.reference_generation++;
        if (op==HIL_SCENARIO) {
            settings.sensor_source=(HilSource)a[0];
            settings.condition=(HilCondition)a[1];
            settings.profile=(HilProfile)a[2];
            settings.param1_mdeg=a[3];
            settings.param2_ms=a[4];
            settings.param3_mdeg_s=settings.profile==HIL_PROFILE_RAMP ? a[5] : 0;
            settings.base_mdeg=settings.profile==HIL_PROFILE_STEP ? a[5] : 0;
            settings.disturbance_mnm=settings.profile==HIL_PROFILE_HOLD ? a[5] : 0;
            settings.scenario_generation++;
        }
        settings.until_ms=now+HIL_LEASE_MS; result="OK";
    }
    taskEXIT_CRITICAL(); return result;
}
#ifndef ATLAS_ROLL_DEMO
#define ATLAS_ROLL_DEMO 0
#endif
#if ATLAS_ROLL_DEMO
#if !ATLAS_HIL_ADRC
#error "ATLAS_ROLL_DEMO needs ATLAS_HIL_ADRC"
#endif
/* Standalone roll demonstration image. NOT FOR FLIGHT.
 * With no laptop, switch SW2 (PF12, high = on) starts a real-IMU session on the stop-the-roll
 * law, which renews its own lease, so rolling the rocket by hand moves the tabs. Switching SW2
 * off ends it at neutral. SW2 must be seen off after power-on, and again after any stop (a
 * commanded HIL_STOP, a sensor stop, a phase change), before on starts a session: a switch left
 * on never moves the tabs by itself. It is an ordinary HIL session otherwise: Calibration only,
 * deployment disarmed and inhibited (it does not start while armed).
 * Settings (bench display, see roll_adrc.h): the law sees RATE_X times the measured roll rate
 * beyond a dead zone, and the servos show ANGLE_X times the angle the law commands. */
#ifndef ATLAS_ROLL_DEMO_SPEED_MM_S
#define ATLAS_ROLL_DEMO_SPEED_MM_S 200000   /* Virtual airspeed, mid coast. */
#endif
#ifndef ATLAS_ROLL_DEMO_RATE_X100
#define ATLAS_ROLL_DEMO_RATE_X100 2000      /* Roll-rate multiplier x20. */
#endif
#ifndef ATLAS_ROLL_DEMO_ANGLE_X100
#define ATLAS_ROLL_DEMO_ANGLE_X100 1000     /* Tab-angle multiplier x10. */
#endif
#ifndef ATLAS_ROLL_DEMO_DEADZONE_MDEG_S
#define ATLAS_ROLL_DEMO_DEADZONE_MDEG_S 1000 /* 1 deg/s of real roll rate. */
#endif
#ifndef ATLAS_ROLL_DEMO_CAP_MDEG
#define ATLAS_ROLL_DEMO_CAP_MDEG 30000      /* Tab travel limit each way. */
#endif
#ifndef ATLAS_ROLL_DEMO_DIRECTIONS
#define ATLAS_ROLL_DEMO_DIRECTIONS -1,-1,-1,-1 /* PWM3,4,5,6 as measured on the rocket. */
#endif
enum { DEMO_SOURCE=7, DEMO_SETTLE_MS=3000, DEMO_DEBOUNCE_MS=100 };
#ifdef __arm__
static bool demo_switch(void) {
    static bool ready;
    if (!ready) {
        __HAL_RCC_GPIOF_CLK_ENABLE();
        GPIO_InitTypeDef pin={.Pin=GPIO_PIN_12,.Mode=GPIO_MODE_INPUT,.Pull=GPIO_NOPULL};
        HAL_GPIO_Init(GPIOF,&pin);
        ready=true;
    }
    return HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_12)==GPIO_PIN_SET;
}
#else
bool roll_demo_switch_host; /* Host tests set the switch. */
static bool demo_switch(void) { return roll_demo_switch_host; }
#endif
static uint32_t demo_id=0x444D0000u,demo_change_ms;
void buzzer_request(unsigned hz,unsigned duration_ms);
/* Roll-gyro offset at rest, learned while no session runs: the mean of half a second of samples
 * that stayed within 2 deg/s of each other. A switch-started session uses it to control from the
 * first sample instead of waiting for the estimator to align, which needs the rocket untouched. */
static struct { float sum,low,high,offset; uint32_t count; bool valid,estimator; } demo_gyro;
static void demo_learn(const EstimatorControlSample *sample,uint32_t us) {
    if (sample->time_us!=us || !isfinite(sample->gyro_x_rad_s)) { demo_gyro.count=0; return; }
    float g=sample->gyro_x_rad_s;
    if (!demo_gyro.count) { demo_gyro.sum=0.0f; demo_gyro.low=demo_gyro.high=g; }
    demo_gyro.sum+=g; demo_gyro.low=fminf(demo_gyro.low,g); demo_gyro.high=fmaxf(demo_gyro.high,g);
    if (++demo_gyro.count<480u) return;
    float mean=demo_gyro.sum/480.0f;
    if (demo_gyro.high-demo_gyro.low<2.0f*ROLL_DEG && fabsf(mean)<10.0f*ROLL_DEG) { demo_gyro.offset=mean; demo_gyro.valid=true; }
    demo_gyro.count=0;
}
static bool demo_raw,demo_on,demo_released;
static void demo_service(void) {
    uint32_t now=HAL_GetTick();
    bool raw=demo_switch();
    if (raw!=demo_raw) { demo_raw=raw; demo_change_ms=now; }
    if ((uint32_t)(now-demo_change_ms)>=DEMO_DEBOUNCE_MS) demo_on=demo_raw;
    taskENTER_CRITICAL();
    bool ours=settings.enabled && settings.source==DEMO_SOURCE;
    if (ours && demo_on) settings.until_ms=now+HIL_LEASE_MS; /* No laptop: the session renews itself. */
    bool busy=settings.enabled || running || interlocked;
    taskEXIT_CRITICAL();
    if (ours && !demo_on) { hil_request(HIL_STOP,++demo_id,0,NULL,DEMO_SOURCE); return; }
    if (!demo_on) { /* Released only by a debounced off, not by the debounce delay of an on. */
        if (!busy && !demo_raw && (uint32_t)(now-demo_change_ms)>=DEMO_DEBOUNCE_MS) demo_released=true;
        return;
    }
    if (now<DEMO_SETTLE_MS) return; /* Just powered: wait, the switch may already be on its way. */
    /* On while a start is not allowed (another session, not Calibration): that on is spent. */
    if (busy || !demo_released || current_phase()!=CALIBRATION) { demo_released=false; return; }
    demo_released=false; /* Whatever happens next, on again needs off first. */
    const int32_t start[6]={700000,ATLAS_ROLL_DEMO_CAP_MDEG,ATLAS_ROLL_DEMO_DIRECTIONS};
    if (strcmp(hil_request(HIL_START,++demo_id,ATLAS_ROLL_DEMO_SPEED_MM_S,start,DEMO_SOURCE),"QUEUED")) return;
    const int32_t law[6]={HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,ATLAS_ROLL_DEMO_DEADZONE_MDEG_S,
                          ATLAS_ROLL_DEMO_RATE_X100,ATLAS_ROLL_DEMO_ANGLE_X100};
    hil_request(HIL_SCENARIO,demo_id,demo_id,law,DEMO_SOURCE);
    demo_gyro.estimator=false;
    buzzer_request(2700,200); /* Live. */
}
#endif
void hil_reset(void) {
    taskENTER_CRITICAL();
    bool release=interlocked,was_running=running;
    end(HIL_STOP_RESET); running=interlocked=false;
    have_base=have_step_us=false; scenario_us=0;
    telemetry=(HilTelemetry){0};
    taskEXIT_CRITICAL();
    if (was_running) estimator_bench_mode(false);
    if (release) pyro_hil_inhibit(false);
    roll_neutral(&controller,ROLL_INHIBIT_ESTIMATE);
}
bool hil_ride_through(void) {
#if ATLAS_HIL_ADRC
    if (running && rate_only && controller.have_reference &&
        (uint32_t)(HAL_GetTick()-rate_tick)<=RIDE_THROUGH_MS) { ridden++; return true; }
#endif
    return false;
}
void hil_fault(void) {
    /* Only an active session can be stopped by a sensor fault: a late fault report must not
     * relabel a session that has already ended for another reason (timeout, operator). */
    taskENTER_CRITICAL(); if (settings.enabled) end(HIL_STOP_SENSOR); taskEXIT_CRITICAL();
    roll_neutral(&controller,ROLL_INHIBIT_ESTIMATE);
}
bool hil_step(uint32_t us,const EstimatorControlSample *sample,const RollConfig *flight,RollOutput *out) {
    HilSettings s;
#if ATLAS_ROLL_DEMO
    demo_service();
#endif
    taskENTER_CRITICAL();
    if (settings.enabled && current_phase()!=CALIBRATION) end(HIL_STOP_PHASE);
    if (settings.enabled && (int32_t)(HAL_GetTick()-settings.until_ms)>=0) end(HIL_STOP_TIMEOUT);
    s=settings;
    taskEXIT_CRITICAL();
    if (!s.enabled) {
#if ATLAS_ROLL_DEMO
        demo_learn(sample,us);
#endif
        if (running) {
            estimator_bench_mode(false);
            taskENTER_CRITICAL(); running=false; have_base=have_step_us=false; taskEXIT_CRITICAL();
        }
        if (interlocked) { pyro_hil_inhibit(false); taskENTER_CRITICAL(); interlocked=false; taskEXIT_CRITICAL(); }
        return false;
    }
    if (!running) {
        RollConfig cfg=*flight;
        cfg.inverse=cfd_roll_inverse_msl; cfg.damping=NULL; cfg.model=NULL;
        cfg.fin_limit_rad=(float)s.limit_mdeg*(ROLL_DEG*0.001f);
        for (unsigned i=0;i<4;i++) cfg.channel[i].direction=s.direction[i];
#if ATLAS_HIL_ADRC
        session_config=cfg;
        roll_adrc_init(&controller,&cfg,law_closed(&s),law_hold(&s)); law_start(&s);
#else
        roll_init(&controller,&cfg);
#endif
        applied_reference=s.reference_generation;
        applied_scenario=s.scenario_generation;
        active_source=s.sensor_source;
        scenario_us=0; prev_step_us=us; have_step_us=false;
        vertical_base(base_q);
        have_base=(s.sensor_source==HIL_SOURCE_SYNTHETIC);
        if (s.sensor_source==HIL_SOURCE_IMU) estimator_bench_mode(true);
        taskENTER_CRITICAL(); running=true; taskEXIT_CRITICAL();
        if (s.sensor_source==HIL_SOURCE_IMU) {
            *out=controller.output;
            return true; /* Discard the pre-reset estimator snapshot. */
        }
    }
    if (applied_scenario!=s.scenario_generation) {
        if (s.sensor_source!=active_source) {
            if (s.sensor_source==HIL_SOURCE_IMU) {
                estimator_bench_mode(true);
                have_base=false;
            } else {
                estimator_bench_mode(false);
                vertical_base(base_q);
                have_base=true;
            }
            active_source=s.sensor_source;
        }
        scenario_us=0; have_step_us=false;
        controller.integral=0.0f;
#if ATLAS_HIL_ADRC
        {   /* New scenario: restart the law (open or closed loop) and the plant. */
            bool had=controller.have_reference; float ref[4];
            memcpy(ref,controller.reference,sizeof ref);
            roll_adrc_init(&controller,&session_config,law_closed(&s),law_hold(&s));
            if (had) roll_set_reference(&controller,ref);
            law_start(&s);
        }
#endif
        if (s.sensor_source==HIL_SOURCE_IMU && !have_base) {
            controller.have_reference=false;
            roll_neutral(&controller,ROLL_INHIBIT_REFERENCE);
        }
        applied_scenario=s.scenario_generation;
    }
    if (applied_reference!=s.reference_generation) {
        if (s.sensor_source==HIL_SOURCE_IMU) {
            have_base=false;
            controller.have_reference=false;
            roll_neutral(&controller,ROLL_INHIBIT_REFERENCE);
        } else {
            scenario_us=0; have_step_us=false;
            controller.integral=0.0f;
#if ATLAS_HIL_ADRC
            plant_reset(&s);
#endif
        }
        applied_reference=s.reference_generation;
    }
    uint32_t step_us=0;
    if (have_step_us) {
        uint32_t dt_us=us-prev_step_us;
        if (dt_us>20000u) dt_us=1042u;
        scenario_us+=dt_us; step_us=dt_us;
    }
    (void)step_us;
    prev_step_us=us; have_step_us=true;

    float demand_deg=compute_demand_deg(&s,scenario_us);
#if ATLAS_HIL_ADRC
    if (rate_only && s.sensor_source==HIL_SOURCE_IMU) demand_deg=0.0f; /* See law_start(). */
#endif
    float sensor_deg=0.0f;
    bool sensor_valid=false;
    int32_t fault_active=0;
    RollInput input={0};
    input.time_us=us;
    input.use_flight_phase=true;
    input.flight_phase=ROLL_COAST;

    if (s.sensor_source==HIL_SOURCE_IMU) {
        bool fresh=sample->valid && sample->time_us==us;
#if ATLAS_ROLL_DEMO
        if (fresh && !demo_gyro.estimator && s.source==DEMO_SOURCE) { /* The estimator is now aligned: use it. */
            demo_gyro.estimator=true; memcpy(base_q,sample->state.q,sizeof base_q); have_base=true;
        }
        if (rate_only && s.source==DEMO_SOURCE && !controller.have_reference && !fresh && demo_gyro.valid &&
            sample->time_us==us) { /* Switch-started: live at once on the gyro and its learned offset. */
            vertical_base(base_q); have_base=true; roll_set_reference(&controller,base_q);
        }
#endif
#if ATLAS_HIL_ADRC
        bool gyro_only=false;
        if (rate_only && controller.have_reference && !fresh) {
            /* No attitude for this sample. With a current gyro reading the stop-the-roll law
             * carries on; without one the last command is held, for a bounded time. */
            if (sample->time_us!=us || !isfinite(sample->gyro_x_rad_s) || !isfinite(sample->state.bg[0])) {
                if ((uint32_t)(HAL_GetTick()-rate_tick)>RIDE_THROUGH_MS) hil_fault(); else ridden++;
                *out=controller.output; return true;
            }
            gyro_only=true;
        }
        if (!gyro_only)
#endif
        if (controller.have_reference && !fresh) {
            hil_fault(); *out=controller.output; return true;
        }
        if (fresh && !have_base) {
            memcpy(base_q,sample->state.q,sizeof base_q);
            have_base=true;
        }
        if (have_base) {
            float q_ref[4];
            rotate_roll(base_q,demand_deg*ROLL_DEG,q_ref);
            roll_set_reference(&controller,q_ref);
            float err=0.0f;
            if (fresh && roll_error(sample->state.q,base_q,&err)) sensor_deg=-err/ROLL_DEG;
        }
        sensor_valid=fresh;
        input.state=sample->state;
        input.valid=fresh;
        input.gyro_x_rad_s=sample->gyro_x_rad_s;
        input.axial_specific_force=sample->axial_specific_force;
#if ATLAS_HIL_ADRC
        if (sample->time_us==us) rate_tick=HAL_GetTick();
        if (fresh) turned_rad=sensor_deg*ROLL_DEG;
        else if (gyro_only) {
            /* The readout angle continues by integrating the gyro; the law does not use it. */
#if ATLAS_ROLL_DEMO
            if (s.source==DEMO_SOURCE && !demo_gyro.estimator) input.state.bg[0]=demo_gyro.offset;
#endif
            turned_rad+=(sample->gyro_x_rad_s-input.state.bg[0])*(float)step_us*1.0e-6f;
            sensor_deg=turned_rad/ROLL_DEG;
            rotate_roll(base_q,turned_rad,input.state.q);
            sensor_valid=input.valid=true;
            fault_active=4; /* Reported: running on the gyro alone. */
        }
#endif
    } else {
        float q_ref[4],gyro_x=0.0f;
#if ATLAS_HIL_ADRC
        plant_step(&s,(float)step_us*1.0e-6f);
        demand_deg+=plant.hold_deg;
#endif
        rotate_roll(base_q,demand_deg*ROLL_DEG,q_ref);
        roll_set_reference(&controller,q_ref);
        compute_synthetic_sensor(s.condition,scenario_us,&sensor_deg,&gyro_x,&sensor_valid,&fault_active);
        rotate_roll(base_q,sensor_deg*ROLL_DEG,input.state.q);
        input.gyro_x_rad_s=gyro_x;
        input.valid=sensor_valid;
    }

    /* Virtual ascending coast only in the control copy. Navigation and actual
     * flight/deployment evidence never receive synthetic position/velocity. */
    input.state.p[0]=input.state.p[1]=0.0f;
    input.state.p[2]=-(float)s.altitude_mm*0.001f;
    input.state.v[0]=input.state.v[1]=0.0f;
    input.state.v[2]=-(float)s.speed_mm_s*0.001f;
#if ATLAS_HIL_ADRC
    roll_adrc_step(&controller,&input);
#else
    roll_step(&controller,&input);
#endif
    bool ready=(s.sensor_source==HIL_SOURCE_IMU ? sensor_valid : true) && controller.have_reference;
    taskENTER_CRITICAL();
    settings.ready=ready;
    telemetry.demand_mdeg=(int32_t)lroundf(demand_deg*1000.0f);
    telemetry.sensor_mdeg=sensor_valid ? (int32_t)lroundf(sensor_deg*1000.0f) : 0;
    telemetry.sensor_valid=sensor_valid;
    telemetry.fault_active=fault_active;
    taskEXIT_CRITICAL();
    *out=controller.output;
    return true;
}
void hil_report(void) {
    taskENTER_CRITICAL();
    HilSettings s=settings;
    HilTelemetry tel=telemetry;
    taskEXIT_CRITICAL();
    int32_t remaining=(int32_t)(s.until_ms-HAL_GetTick());
    Record r={.kind=HIL_STATUS,.value={s.enabled,(int32_t)s.session,s.speed_mm_s,s.altitude_mm,s.limit_mdeg,
        s.direction[0],s.direction[1],s.direction[2],s.direction[3],s.enabled && remaining>0 ? remaining : 0,
        s.ready,(int32_t)s.stop_reason}};
    publish(&r);
    if (s.enabled) {
#if ATLAS_HIL_ADRC
        /* Outside RAMP this field is unused: it carries the longest law step, microseconds. */
        if (s.profile!=HIL_PROFILE_RAMP) s.param3_mdeg_s=(int32_t)roll_adrc_worst_us();
        /* Outside STEP this field is unused: sample faults ridden through in this scenario. */
        if (s.profile!=HIL_PROFILE_STEP) s.base_mdeg=(int32_t)ridden;
#endif
        Record sr={.kind=HIL_TELEMETRY,.value={(int32_t)s.session,(int32_t)s.sensor_source,
            (int32_t)s.condition,(int32_t)s.profile,tel.demand_mdeg,tel.sensor_mdeg,
            tel.sensor_valid ? 1 : 0,tel.fault_active,s.param1_mdeg,s.param2_ms,
            s.param3_mdeg_s,s.base_mdeg}};
        publish(&sr);
    }
}
float hil_integral(void) { return controller.integral; }
