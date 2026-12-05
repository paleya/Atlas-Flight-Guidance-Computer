#include "onboard.h"
#include "navigation.h"
#include "replay_async.h"
#include "airframe_calibration.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static Navigation navigation;
static NavReplayWorker replay_worker;
static volatile uint32_t navigation_generation;
static void lock_navigation(void) { taskENTER_CRITICAL(); }
static void unlock_navigation(void) { taskEXIT_CRITICAL(); }
static const NavShared shared={&navigation,&navigation_generation,lock_navigation,unlock_navigation};
static struct { float p[3],v[3],variance[6]; uint32_t epoch; bool pending; } gnss;
static NavOrigin origin;
static NavTime clock_anchor;
static EstimatorStatus status, output_status;
static EskfState output_state;
static EstimatorControlSample control_sample;
static Kinematics kinematics;
static float initial_position[3], initial_velocity[3];
static float pad_msl_m;
static float high_g[3], magnetic[3], pressure_pa, temperature_k;
static uint32_t high_g_us, magnetic_us, pressure_us;
static bool have_high_g, have_magnetic, have_pressure, magnetic_pending, fault;
static bool bench_alignment;
/* Why the estimator last declared a fault, kept across resets so it can still be read and
 * logged afterwards. Reason: 1 a sample was missed, 2 an IMU sample was out of range, 3 the
 * interval between IMU samples was outside 0.5..1.5 ms, 10 + the filter's result code when its
 * prediction failed (12 invalid input, 14 stale, 17 numeric: state or covariance check).
 * Detail: samples missed, or the sample interval in microseconds. */
static uint32_t fault_reason, fault_detail, fault_samples, fault_time_us, fault_count;
static void set_fault(uint32_t reason, uint32_t detail, uint32_t time_us) {
    if (!fault) {
        fault_reason=reason; fault_detail=detail; fault_samples=status.samples; fault_time_us=time_us; fault_count++;
    }
    fault=true;
}
void estimator_last_fault(uint32_t out[5]) {
    out[0]=fault_reason; out[1]=fault_detail; out[2]=fault_samples; out[3]=fault_time_us; out[4]=fault_count;
}
static uint32_t previous_imu_us;
static bool have_imu_time;
typedef struct {
    uint8_t pvt[92];
    uint32_t arrival_us, pps_us;
    bool have_pps, pending;
} FixMailbox;
static FixMailbox fixes;
static struct { int32_t pa, centi_c; uint32_t us; bool pending, raw_valid, trusted; } pressures;

void estimator_init(void) {
    bench_alignment=false;
    EskfConfig config; eskf_default_config(&config);
    memcpy(config.mag_offset,atlas_mag_offset,sizeof config.mag_offset);
    memcpy(config.mag_softiron,atlas_mag_softiron,sizeof config.mag_softiron);
    config.declination_rad=atlas_declination_rad;
    /* A higher-priority motion reset invalidates an in-progress background job.
     * Its private scratch is deliberately left alone until its owner resumes. */
    navigation_generation++;
    nav_init(&navigation,&config);
    origin=(NavOrigin){0}; clock_anchor=(NavTime){0}; status=(EstimatorStatus){0};
    have_high_g=have_magnetic=have_pressure=magnetic_pending=fault=false;
    previous_imu_us=0; have_imu_time=false;
    taskENTER_CRITICAL();
    fixes=(FixMailbox){0}; pressures.pending=false;
    gnss.pending=false;
    output_state=(EskfState){0}; output_status=status;
    control_sample=(EstimatorControlSample){0}; pad_msl_m=0.0f;
    kinematics=(Kinematics){0};
    taskEXIT_CRITICAL();
}
void estimator_bench_mode(bool enabled) {
    estimator_init(); bench_alignment=enabled;
}
void estimator_high_g(const Record *r, uint32_t us) {
    nav_adxl_body(r->value,high_g); high_g_us=us; have_high_g=true;
}
void estimator_magnetic(const Record *r, uint32_t us) {
    nav_mmc_body(r->value,magnetic); magnetic_us=us; have_magnetic=magnetic_pending=true;
}
void estimator_pressure(const Record *r, uint32_t us) {
    taskENTER_CRITICAL();
    if (pressures.pending) status.inbox_overruns++;
    pressures.pa=r->value[2]; pressures.centi_c=r->value[3]; pressures.us=us; pressures.pending=true;
    /* Acquisition validity is separate from the last observer trust state. A
       duplicate/rejected raw sample must not inherit an older qualification. */
    pressures.raw_valid=r->value[6]==1;
    pressures.trusted=pressures.raw_valid && r->value[9]==1;
    taskEXIT_CRITICAL();
}
void estimator_pvt(const uint8_t pvt[92], uint32_t arrival, uint32_t pps, bool have_pps) {
    taskENTER_CRITICAL();
    if (fixes.pending) status.inbox_overruns++;
    memcpy(fixes.pvt,pvt,92); fixes.arrival_us=arrival; fixes.pps_us=pps;
    fixes.have_pps=have_pps; fixes.pending=true;
    taskEXIT_CRITICAL();
}
void estimator_gap(uint32_t missed) {
    status.missed_samples+=missed;
    /* No FIFO sample exists to reconstruct a missed interval. Never silently
     * integrate a repeated register value. Pre-launch alignment restarts. */
    if (navigation.filter.aligned) set_fault(1,missed,previous_imu_us);
    else navigation.alignment=(EskfAlignment){0};
    taskENTER_CRITICAL();
    output_status.missed_samples=status.missed_samples;
    if (fault) output_status.valid=false;
    if (fault) { control_sample.valid=false; control_sample.faulted=true; }
    taskEXIT_CRITICAL();
}
void estimator_timing(uint32_t elapsed) {
    if (elapsed>status.worst_step_us) status.worst_step_us=elapsed;
}
void estimator_replay_timing(uint32_t elapsed) {
    taskENTER_CRITICAL();
    if (elapsed>status.worst_replay_us) status.worst_replay_us=elapsed;
    taskEXIT_CRITICAL();
}
static void result(unsigned sensor, EskfResult r) {
    if (r==ESKF_OK) status.accepted[sensor]++;
    else if (r==ESKF_REJECTED) status.rejected[sensor]++;
    else status.invalid[sensor]++;
}
void estimator_step(const Record *raw, uint32_t us, Phase phase) {
    /* Independently enforce acquisition cadence, including before alignment.
     * Repeated, reordered and delayed samples cannot accumulate a stationary
     * alignment or bridge an unobserved flight interval. */
    uint32_t elapsed=us-previous_imu_us;
    bool raw_valid=raw->kind==IMU;
    for (unsigned i=1;i<=3;i++)
        raw_valid=raw_valid && raw->value[i]>INT16_MIN && raw->value[i]<INT16_MAX;
    if (!raw_valid || (have_imu_time && (elapsed<500u || elapsed>1500u))) {
        if (navigation.filter.aligned) set_fault(raw_valid ? 3u : 2u,elapsed,us);
        else navigation.alignment=(EskfAlignment){0};
    }
    previous_imu_us=us; have_imu_time=true;
    EskfImu imu={0}; nav_lsm_body(&raw->value[1],&raw->value[4],&imu);
    /* ADXL is read just after this IMU edge on the shared motion task. */
    int32_t high_g_age=(int32_t)(us-high_g_us);
    imu.adxl_valid=have_high_g && high_g_age>=-1000 && high_g_age<=2000;
    memcpy(imu.adxl,high_g,sizeof high_g);
    bool pressure_pending, pressure_trusted=false;
    FixMailbox fix={0};
    taskENTER_CRITICAL();
    pressure_pending=pressures.pending;
    if (pressure_pending) {
        pressure_pa=(float)pressures.pa; temperature_k=273.15f+(float)pressures.centi_c*0.01f;
        pressure_trusted=pressures.trusted;
        pressure_us=pressures.us; have_pressure=pressures.raw_valid; pressures.pending=false;
    }
    /* Keep the next GNSS packet pending until the previous replay commits. */
    if (fixes.pending && !navigation.replay_active && !gnss.pending) { fix=fixes; fixes.pending=false; }
    taskEXIT_CRITICAL();
    status.samples++;
    bool pad=phase==ON_PAD;
    if (fix.pending) {
        if (pad && !origin.valid && nav_origin_set(&origin,fix.pvt))
            pad_msl_m=(float)(int32_t)read_u32le(fix.pvt+36)*0.001f;
        if (fix.have_pps) nav_time_anchor(&clock_anchor,fix.pvt,fix.pps_us,fix.arrival_us);
    }
    if (!navigation.filter.aligned) {
        if (raw_valid && (pad || (bench_alignment && phase==CALIBRATION))) {
            bool references=have_magnetic && have_pressure && us-magnetic_us<100000u && us-pressure_us<200000u;
            EskfResult r=eskf_align(&navigation.filter,&navigation.alignment,&imu,
                                    references ? magnetic : NULL,pressure_pa,temperature_k);
            if (r==ESKF_OK) {
                taskENTER_CRITICAL();
                memcpy(navigation.filter.x.p,initial_position,sizeof initial_position);
                memcpy(navigation.filter.x.v,initial_velocity,sizeof initial_velocity);
                taskEXIT_CRITICAL();
                nav_start(&navigation,us);
            }
        }
    } else if (!fault) {
        EskfResult r=nav_predict(&navigation,us,&imu);
        if (r!=ESKF_OK) set_fault(10u+(uint32_t)r,elapsed,us);
        if (!fault && pressure_pending) {
            if (us-pressure_us<=100000u) result(0,nav_baro_qualified(&navigation,pressure_pa,pressure_trusted));
            else status.invalid[0]++;
        }
        if (!fault && magnetic_pending) {
            if (us-magnetic_us<=20000u) result(1,nav_mag(&navigation,magnetic));
            else status.invalid[1]++;
        }
        if (!fault && fix.pending && origin.valid) {
            float p[3],v[3],variance[6]; uint32_t epoch;
            if (!nav_time_epoch(&clock_anchor,read_u32le(fix.pvt),us,&epoch)) status.time_failures++;
            else if (!nav_pvt_measurement(&origin,fix.pvt,p,v,variance)) status.invalid[2]++;
            else {
                taskENTER_CRITICAL();
                memcpy(gnss.p,p,sizeof p); memcpy(gnss.v,v,sizeof v); memcpy(gnss.variance,variance,sizeof variance);
                gnss.epoch=epoch; gnss.pending=true;
                taskEXIT_CRITICAL();
            }
        }
    }
    magnetic_pending=false;
    status.aligned=navigation.filter.aligned; status.valid=status.aligned && !fault;
    status.replaying=navigation.replay_active; status.origin_set=origin.valid;
    kinematics_update(&kinematics,&navigation.filter.x,imu.gyro,
                      navigation.filter.high_g ? imu.adxl : imu.lsm,us,status.valid);
    taskENTER_CRITICAL();
    output_state=navigation.filter.x; output_status=status;
    control_sample=(EstimatorControlSample){.state=output_state,.motion=kinematics,.time_us=us,
        .gyro_x_rad_s=imu.gyro[0],
        .axial_specific_force=(navigation.filter.high_g ? imu.adxl[0] : imu.lsm[0])-output_state.ba[0],
        .valid=status.valid,.have_pad_msl=origin.valid,.pad_msl_m=pad_msl_m,.faulted=fault};
    taskEXIT_CRITICAL();
}
bool estimator_initial_state(const int32_t values[6]) {
    if (!values) return false;
    for (unsigned i=0;i<6;i++) {
        int32_t bound=i<3 ? 100000000 : 500000;
        if (values[i]<-bound || values[i]>bound) return false;
    }
    taskENTER_CRITICAL();
    for (unsigned i=0;i<3;i++) { initial_position[i]=(float)values[i]*0.001f; initial_velocity[i]=(float)values[i+3]*0.001f; }
    taskEXIT_CRITICAL(); return true;
}
bool estimator_snapshot(EskfState *state, EstimatorStatus *out) {
    taskENTER_CRITICAL();
    if (state) *state=output_state;
    if (out) *out=output_status;
    bool valid=output_status.valid;
    taskEXIT_CRITICAL();
    return valid;
}
bool estimator_control_sample(EstimatorControlSample *out) {
    if (!out) return false;
    taskENTER_CRITICAL(); *out=control_sample; taskEXIT_CRITICAL();
    return out->valid;
}
void estimator_background(void) {
    float p[3],v[3],variance[6]; uint32_t epoch=0, generation;
    bool begin=false, ready;
    taskENTER_CRITICAL();
    generation=navigation_generation;
    ready=navigation.filter.aligned && navigation.count && !fault;
    if (ready && gnss.pending && (!replay_worker.active || replay_worker.generation!=generation)) {
        memcpy(p,gnss.p,sizeof p); memcpy(v,gnss.v,sizeof v); memcpy(variance,gnss.variance,sizeof variance);
        epoch=gnss.epoch; gnss.pending=false; begin=true;
    }
    taskEXIT_CRITICAL();
    if (!ready) return;
    EskfResult r=ESKF_BUSY;
    if (begin) r=nav_async_begin(&shared,&replay_worker,generation,epoch,p,v,variance);
    if (begin && r!=ESKF_OK) {
        taskENTER_CRITICAL();
        if (generation==navigation_generation) result(2,r);
        taskEXIT_CRITICAL();
    } else if (replay_worker.active) {
        r=nav_async_advance(&shared,&replay_worker,8);
        taskENTER_CRITICAL();
        if (generation==navigation_generation) {
            if (r==ESKF_OK) status.accepted[2]++;
            else if (r!=ESKF_BUSY) status.invalid[2]++;
        }
        taskEXIT_CRITICAL();
    }
}
