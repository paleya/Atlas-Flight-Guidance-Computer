#include "hil.h"
#include "cfd.h"
#include "runtime.h"
#include "pyro_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

typedef struct {
    uint32_t session, until_ms, reference_generation, scenario_generation;
    int32_t speed_mm_s, altitude_mm, limit_mdeg, direction[4];
    unsigned source, stop_reason;
    bool enabled, ready;
    HilSource sensor_source;
    HilCondition condition;
    HilProfile profile;
    int32_t param1_mdeg, param2_ms, param3_mdeg_s, base_mdeg;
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
            settings.scenario_generation++;
        }
        settings.until_ms=now+HIL_LEASE_MS; result="OK";
    }
    taskEXIT_CRITICAL(); return result;
}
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
void hil_fault(void) {
    taskENTER_CRITICAL(); end(HIL_STOP_SENSOR); taskEXIT_CRITICAL();
    roll_neutral(&controller,ROLL_INHIBIT_ESTIMATE);
}
bool hil_step(uint32_t us,const EstimatorControlSample *sample,const RollConfig *flight,RollOutput *out) {
    HilSettings s;
    taskENTER_CRITICAL();
    if (settings.enabled && current_phase()!=CALIBRATION) end(HIL_STOP_PHASE);
    if (settings.enabled && (int32_t)(HAL_GetTick()-settings.until_ms)>=0) end(HIL_STOP_TIMEOUT);
    s=settings;
    taskEXIT_CRITICAL();
    if (!s.enabled) {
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
        roll_init(&controller,&cfg);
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
        }
        applied_reference=s.reference_generation;
    }
    if (have_step_us) {
        uint32_t dt_us=us-prev_step_us;
        if (dt_us>20000u) dt_us=1042u;
        scenario_us+=dt_us;
    }
    prev_step_us=us; have_step_us=true;

    float demand_deg=compute_demand_deg(&s,scenario_us);
    float sensor_deg=0.0f;
    bool sensor_valid=false;
    int32_t fault_active=0;
    RollInput input={0};
    input.time_us=us;
    input.use_flight_phase=true;
    input.flight_phase=ROLL_COAST;

    if (s.sensor_source==HIL_SOURCE_IMU) {
        bool fresh=sample->valid && sample->time_us==us;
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
    } else {
        float q_ref[4],gyro_x=0.0f;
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
    roll_step(&controller,&input);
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
        Record sr={.kind=HIL_TELEMETRY,.value={(int32_t)s.session,(int32_t)s.sensor_source,
            (int32_t)s.condition,(int32_t)s.profile,tel.demand_mdeg,tel.sensor_mdeg,
            tel.sensor_valid ? 1 : 0,tel.fault_active,s.param1_mdeg,s.param2_ms,
            s.param3_mdeg_s,s.base_mdeg}};
        publish(&sr);
    }
}
float hil_integral(void) { return controller.integral; }
