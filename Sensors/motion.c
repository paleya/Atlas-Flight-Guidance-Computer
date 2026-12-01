#include "devices.h"
#include "onboard.h"
#include "roll_flight.h"
#include "hil.h"
#include "FreeRTOS.h"
#include "task.h"
#include <limits.h>
#include <math.h>

volatile uint32_t imu_edges;
static volatile uint32_t edge_us;
static osThreadId_t owner;
void motion_irq(void) {
    edge_us=__HAL_TIM_GET_COUNTER(&htim2);
    imu_edges++;
    /* EXTI priority 1 must not call FreeRTOS (max syscall priority is 5). */
    NVIC_SetPendingIRQ(TIM6_DAC_IRQn);
}
void TIM6_DAC_IRQHandler(void) {
    /* Software-only deferred wakeup; TIM6 and DAC are not enabled. */
    if (owner) osThreadFlagsSet(owner,1u);
}
static int32_t scaled(float value, float scale, bool available) {
    if (!available) return INT32_MIN;
    float v=value*scale;
    if (!isfinite(v) || v>=2147483648.0f || v<=-2147483648.0f) return INT32_MIN;
    return (int32_t)v;
}
static void report_estimate(void) {
    EskfState x; EstimatorStatus s;
    estimator_snapshot(&x,&s);
    Record r={.kind=ESTIMATED_STATE};
    for (unsigned i=0; i<3; i++) { r.value[i]=scaled(x.p[i],1000.0f,s.valid); r.value[i+3]=scaled(x.v[i],1000.0f,s.valid); }
    for (unsigned i=0; i<4; i++) r.value[i+6]=scaled(x.q[i],1000000.0f,s.valid);
    r.value[10]=s.valid; r.value[11]=s.origin_set;
    publish(&r);
    r=(Record){.kind=ESTIMATOR_STATUS,.value={(int32_t)s.samples,(int32_t)s.missed_samples,
        s.aligned,s.valid,s.replaying,(int32_t)s.accepted[0],(int32_t)s.accepted[1],
        (int32_t)s.accepted[2],(int32_t)(s.rejected[0]+s.rejected[1]+s.rejected[2]),
        (int32_t)(s.invalid[0]+s.invalid[1]+s.invalid[2]+s.time_failures),
        (int32_t)s.inbox_overruns,(int32_t)s.worst_step_us}};
    publish(&r);
    EstimatorControlSample sample; estimator_control_sample(&sample);
    r=(Record){.kind=ESTIMATED_MOTION,.value={0}};
    for (unsigned i=0;i<3;i++) {
        r.value[i]=scaled(sample.state.p[i],1000.0f,sample.valid);
        r.value[i+3]=scaled(sample.state.v[i],1000.0f,sample.valid);
        r.value[i+6]=scaled(sample.motion.acceleration_ned[i],1000.0f,sample.valid);
    }
    r.value[9]=sample.valid; r.value[10]=(int32_t)sample.time_us; publish(&r);
    r=(Record){.kind=ESTIMATED_POLAR};
    const float *vectors[]={sample.state.p,sample.state.v,sample.motion.acceleration_ned};
    for (unsigned i=0;i<3;i++) {
        float polar[3]={0}; bool angles=sample.valid && kinematics_polar(vectors[i],polar);
        r.value[3*i]=scaled(polar[0],1000.0f,sample.valid);
        r.value[3*i+1]=scaled(polar[1],1000000.0f,angles && (vectors[i][0]!=0 || vectors[i][1]!=0));
        r.value[3*i+2]=scaled(polar[2],1000000.0f,angles);
    }
    r.value[9]=sample.valid; r.value[10]=(int32_t)sample.time_us; publish(&r);
    r=(Record){.kind=ESTIMATED_ANGULAR};
    const unsigned axes[]={1,0,2}; /* MARC body: X span, Y nose, Z normal */
    for (unsigned i=0;i<3;i++) {
        float sign=i==2 ? -1.0f : 1.0f;
        r.value[i]=scaled(sign*sample.motion.angular_rate[axes[i]],1000000.0f,sample.valid);
        r.value[3+i]=scaled(sign*sample.motion.angular_acceleration[axes[i]],1000000.0f,
                            sample.valid && sample.motion.angular_acceleration_valid);
    }
    r.value[6]=sample.valid; r.value[7]=sample.valid && sample.motion.angular_acceleration_valid;
    r.value[8]=(int32_t)sample.time_us; publish(&r);
    flight_roll_report();
    uint32_t last[5]; estimator_last_fault(last);
    r=(Record){.kind=ESTIMATOR_TIMING,.value={(int32_t)s.worst_step_us,(int32_t)s.worst_replay_us,
        (int32_t)last[4],(int32_t)last[0],(int32_t)last[1],(int32_t)last[2],(int32_t)last[3],
        (int32_t)eskf_pivot_repairs}};
    publish(&r);
}
static void poll_high_g(bool *available, SensorReadMode mode) {
    if (*available && !adxl_poll(mode)) {
        *available = false;
        set_device_status(DEV_ADXL, 1);
    }
}

static void poll_magnetic(bool *available, SensorReadMode mode, uint32_t now, uint32_t *last_poll) {
    if (*available && now - *last_poll >= 5) {
        *last_poll = now;
        if (!mmc_poll(mode)) {
            *available = false;
            set_device_status(DEV_MMC, 1);
        }
    }
}

void ReadMotionTask(void *argument) {
    (void)argument;
    if (ATLAS_GROUND) for (;;) { service_alive(TASK_MOTION); osDelay(500); }
    owner=osThreadGetId();
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn,5,0); HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    estimator_init();
    flight_roll_init();
    uint32_t generation=setup_generation(), previous=0, next_setup=0, last_mag=0, last_report=0;
    bool lsm=false, adxl=false, mmc=false;
    for (;;) {
        service_alive(TASK_MOTION);
        uint32_t now=HAL_GetTick();
        bool pad=(current_phase()==CALIBRATION || current_phase()==ON_PAD) && flight_roll_on_pad();
        if (generation!=setup_generation()) {
            generation=setup_generation();
            if (pad) { estimator_init(); flight_roll_init(); lsm=adxl=mmc=false; next_setup=now; }
        }
        /* Blocking resets run before acquisition, never inside a live IMU step.
         * Bus failure invalidates navigation until a new pad alignment. */
        bool retry_secondary=(!adxl || !mmc) && current_phase()==CALIBRATION && !hil_enabled();
        if (((!lsm && pad) || retry_secondary) && (int32_t)(now-next_setup)>=0) {
            bool calibrating=calibration_work_begin();
            /* On-Pad recovery of a failed primary IMU remains allowed. */
            if (!calibrating && (lsm || current_phase()!=ON_PAD)) continue;
            estimator_init();
            flight_roll_init();
            adxl=adxl_start(); mmc=mmc_start();
            osThreadFlagsClear(1u);
            taskENTER_CRITICAL(); previous=imu_edges; taskEXIT_CRITICAL();
            lsm=lsm_start();
            set_device_status(DEV_ADXL,adxl ? 0 : 1);
            set_device_status(DEV_MMC,mmc ? 0 : 1);
            set_device_status(DEV_LSM,lsm ? 0 : 1);
            next_setup=now+2000u;
            if (calibrating) calibration_work_end();
        }
        uint32_t flags=osThreadFlagsWait(1u,osFlagsWaitAny,20);
        if ((flags&osFlagsError) || !lsm) {
            if (lsm) { estimator_gap(1); flight_roll_fault(); lsm=false; set_device_status(DEV_LSM,1); }
            flight_roll_fault(); flight_actuator_service(__HAL_TIM_GET_COUNTER(&htim2));
            now=HAL_GetTick();
            if (now-last_report>=100) { last_report=now; report_estimate(); }
            /* SPI2 still provides raw archive data when the separate SPI3 IMU is offline. */
            poll_high_g(&adxl, SENSOR_ARCHIVE_ONLY);
            poll_magnetic(&mmc, SENSOR_ARCHIVE_ONLY, now, &last_mag);
            continue;
        }
        uint32_t edges, stamp, after;
        do { edges=imu_edges; __DMB(); stamp=edge_us; __DMB(); after=imu_edges; } while (edges!=after);
        uint32_t elapsed=edges-previous; previous=edges;
        if (!elapsed) continue;
        if (elapsed>1) { estimator_gap(elapsed-1); flight_roll_fault(); }
        uint32_t began=__HAL_TIM_GET_COUNTER(&htim2);
        if (began-stamp>1500u) { estimator_gap(1); flight_roll_fault(); }
        poll_high_g(&adxl, SENSOR_NORMAL_READ);
        if (!lsm_poll(stamp)) { estimator_gap(1); flight_roll_fault(); lsm=false; set_device_status(DEV_LSM,1); }
        EstimatorControlSample sample; estimator_control_sample(&sample);
        /* A healthy but not-yet-aligned step still publishes its acquisition
         * timestamp. No-data polls do not: cancel manual leases on that gap too. */
        if (sample.time_us!=stamp) flight_roll_fault();
        FlightMotion evidence={.time_ms=uptime_ms(),.valid=sample.valid && sample.time_us==stamp,
            .axial_force=sample.axial_specific_force,
            .rate_norm=hypotf(hypotf(sample.motion.angular_rate[0],sample.motion.angular_rate[1]),sample.motion.angular_rate[2])};
        for (unsigned i=0;i<3;i++) {
            evidence.velocity[i]=sample.state.v[i]; evidence.acceleration[i]=sample.motion.acceleration_ned[i];
        }
        float rotation[3][3]; eskf_rotation(sample.state.q,rotation); evidence.nose_down=rotation[2][0];
        submit_flight_motion(&evidence);
        flight_roll_step(stamp);
        now=HAL_GetTick();
        poll_magnetic(&mmc, SENSOR_NORMAL_READ, now, &last_mag);
        if (now-last_report>=100) { last_report=now; report_estimate(); }
        estimator_timing(__HAL_TIM_GET_COUNTER(&htim2)-began);
    }
}
