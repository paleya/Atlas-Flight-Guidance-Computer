#include "runtime.h"
#include "devices.h"
#include "onboard.h"
#include "hil.h"
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"motion line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static jmp_buf finished;
static TestTimer timer;
TIM_HandleTypeDef htim2={.Instance=&timer};
static unsigned starts,workers,critical,reports_after_fault,services_after_fault,gaps;
static uint32_t tick;
static bool archive_check, stop_interrupts;
static bool fault_pending, injected_gap, injected_late, injected_no_data;
static uint32_t captured_sample;
static unsigned archive_high_g, archive_mag, normal_high_g, normal_mag;
static unsigned invalid_reports[KIND_COUNT], numeric_reports;
static Phase phase=CALIBRATION;
void ReadMotionTask(void *);
void TIM6_DAC_IRQHandler(void);
uint32_t HAL_GetTick(void) { return tick; }
uint64_t uptime_ms(void) { return tick; }
Phase current_phase(void) { return phase; }
uint32_t setup_generation(void) { return 0; }
bool hil_enabled(void) { return tick>=3000 && tick<6000; }
bool calibration_work_begin(void) { if (phase!=CALIBRATION) return false; workers++; return true; }
void calibration_work_end(void) { CHECK(workers); workers--; }
void taskENTER_CRITICAL(void) { critical++; }
void taskEXIT_CRITICAL(void) { CHECK(critical); critical--; }
void service_alive(Service s) { CHECK(s==TASK_MOTION); }
void set_device_status(Device d,int status) { (void)d; (void)status; }
void publish(Record *r) {
    if (tick>11500 && r->kind==ESTIMATOR_STATUS) reports_after_fault++;
    if (archive_check) {
        unsigned fields;
        switch (r->kind) {
        case ESTIMATED_STATE: fields = 10; break;
        case ESTIMATED_MOTION: case ESTIMATED_POLAR: fields = 9; break;
        case ESTIMATED_ANGULAR: fields = 6; break;
        case ESTIMATOR_STATUS: CHECK(!r->value[3]); invalid_reports[r->kind]++; return;
        default: return;
        }
        CHECK(!r->value[fields]);
        for (unsigned i=0; i<fields; i++) CHECK(r->value[i] == INT32_MIN);
        invalid_reports[r->kind]++;
    } else if (tick < 200 && r->kind == ESTIMATED_STATE) {
        CHECK(r->value[10] == 1 && r->value[0] == 0 && r->value[1] == INT32_MIN &&
              r->value[2] == INT32_MIN && r->value[3] == INT32_MIN && r->value[4] == -1250);
        numeric_reports++;
    } else if (tick < 200 && r->kind == ESTIMATED_POLAR) {
        CHECK(r->value[0] == 2000 && r->value[1] == INT32_MIN && r->value[2] > 0);
        CHECK(r->value[3] == 0 && r->value[4] == INT32_MIN && r->value[5] == INT32_MIN);
    } else if (tick < 200 && r->kind == ESTIMATED_ANGULAR) {
        CHECK(r->value[6] == 1 && r->value[7] == 0 && r->value[0] == 0 && r->value[3] == INT32_MIN);
    }
}
void submit_flight_motion(FlightMotion *m) { (void)m; }
void estimator_init(void) {}
void estimator_gap(uint32_t n) { gaps+=n; fault_pending=true; }
void estimator_timing(uint32_t us) { (void)us; }
void estimator_last_fault(uint32_t out[5]) { for (unsigned i=0;i<5;i++) out[i]=0; }
bool estimator_snapshot(EskfState *x,EstimatorStatus *s) {
    *x = (EskfState){.q={1,0,0,0}, .p={0,NAN,INFINITY}, .v={3000000,-1.25f,0}};
    *s = (EstimatorStatus){.valid=!archive_check && tick<200};
    return s->valid;
}
bool estimator_control_sample(EstimatorControlSample *s) {
    *s=(EstimatorControlSample){.state={.q={1,0,0,0}, .p={0,0,-2}},
        .time_us=captured_sample, .valid=!archive_check && tick<200};
    return s->valid;
}
void flight_roll_init(void) {}
void flight_roll_fault(void) { fault_pending=false; }
void flight_roll_step(uint32_t us) { (void)us; CHECK(!fault_pending); }
void flight_roll_report(void) {}
void flight_actuator_service(uint32_t us) { (void)us; if (tick>11500) services_after_fault++; }
bool flight_roll_on_pad(void) { return phase==CALIBRATION || phase==ON_PAD; }
bool lsm_start(void) {
    CHECK(!hil_enabled() && (phase==CALIBRATION || phase==ON_PAD));
    if (phase==CALIBRATION) CHECK(workers==1);
    starts++;
    return true;
}
bool adxl_start(void) { return archive_check || starts>0; }
bool mmc_start(void) { return archive_check || starts>0; }
bool adxl_poll(SensorReadMode mode) {
    if (mode == SENSOR_ARCHIVE_ONLY) archive_high_g++; else normal_high_g++;
    return tick<8000 || starts>=4;
}
bool mmc_poll(SensorReadMode mode) {
    if (mode == SENSOR_ARCHIVE_ONLY) archive_mag++; else normal_mag++;
    return tick<3500 || starts>=3;
}
bool lsm_poll(uint32_t us) {
    if (!archive_check && tick>=800 && !injected_no_data) {
        injected_no_data=true;
        estimator_gap(1); /* Responsive bus, missing conversion, true poll result. */
        return true;
    }
    captured_sample=us;
    if (archive_check) return stop_interrupts || tick < 50;
    return tick<9000 || (starts>=4 && tick<11000);
}
void osDelay(uint32_t ms) { (void)ms; CHECK(false); }
osThreadId_t osThreadGetId(void) { return &timer; }
uint32_t osThreadFlagsClear(uint32_t f) { CHECK(f==1); return 0; }
uint32_t osThreadFlagsSet(osThreadId_t t,uint32_t f) { CHECK(t==&timer && f==1); return f; }
void HAL_NVIC_SetPriority(unsigned irq,unsigned priority,unsigned sub) { CHECK(irq==TIM6_DAC_IRQn && priority==5 && !sub); }
void HAL_NVIC_EnableIRQ(unsigned irq) { CHECK(irq==TIM6_DAC_IRQn); }
void NVIC_SetPendingIRQ(unsigned irq) { CHECK(irq==TIM6_DAC_IRQn); TIM6_DAC_IRQHandler(); }
uint32_t osThreadFlagsWait(uint32_t f,uint32_t options,uint32_t timeout) {
    CHECK(!critical && !workers && f==1 && options==osFlagsWaitAny && timeout==20);
    if (archive_check && stop_interrupts && tick >= 50) {
        timer.CNT += timeout*1000;
        tick = timer.CNT/1000;
        if (tick >= 400) longjmp(finished,1);
        return osFlagsError;
    }
    timer.CNT+=1042; tick=timer.CNT/1000;
    if (archive_check && tick >= 400) longjmp(finished,1);
    if (tick==2500) CHECK(starts==2); /* Missing secondary sensors retried with healthy primary. */
    if (tick==5500) CHECK(starts==2); /* No reset of an active HIL alignment. */
    if (tick>=7000) phase=ON_PAD;
    if (tick==8500) CHECK(starts==3); /* No secondary reset after On-Pad. */
    if (tick>=10000) phase=BOOST;
    if (tick>=13000) longjmp(finished,1);
    if (!archive_check && tick>=500 && !injected_gap) {
        injected_gap=true; motion_irq(); /* One missed conversion before wakeup. */
    }
    motion_irq(); /* DRDY can continue even when SPI reads fail. */
    if (!archive_check && tick>=750 && !injected_late) {
        injected_late=true; timer.CNT+=1600; tick=timer.CNT/1000;
    }
    return 1;
}
int main(int argc, char **argv) {
    if (argc == 2) {
        stop_interrupts = !strcmp(argv[1], "archive-timeout");
        CHECK(stop_interrupts || !strcmp(argv[1], "archive-read-error"));
        archive_check = true;
    }
    if (!setjmp(finished)) ReadMotionTask(NULL);
    if (archive_check) {
        CHECK(gaps && normal_high_g >= 45 && normal_high_g <= 50 && normal_mag >= 8 && normal_mag <= 10);
        CHECK(archive_high_g >= (stop_interrupts ? 16u : 330u));
        CHECK(archive_mag >= (stop_interrupts ? 16u : 65u));
        CHECK(invalid_reports[ESTIMATED_STATE] == 3 && invalid_reports[ESTIMATED_MOTION] == 3 &&
              invalid_reports[ESTIMATED_POLAR] == 3 && invalid_reports[ESTIMATED_ANGULAR] == 3 &&
              invalid_reports[ESTIMATOR_STATUS] == 3);
        printf("Primary %s: %u archive-only high-g polls and %u magnetic polls after fault.\n",
               stop_interrupts ? "timeout" : "read error", archive_high_g, archive_mag);
        return 0;
    }
    CHECK(starts==4 && gaps>=2 && reports_after_fault>=10 && services_after_fault>1000 && numeric_reports==1);
    CHECK(injected_gap && injected_late && injected_no_data);
    puts("motion recovery, HIL exclusion and continued fault telemetry checks passed");
    return 0;
}
