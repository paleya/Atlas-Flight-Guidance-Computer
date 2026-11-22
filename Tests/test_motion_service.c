#include "runtime.h"
#include "devices.h"
#include "onboard.h"
#include "hil.h"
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
static unsigned archive_high_g, archive_mag, normal_high_g, normal_mag;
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
void publish(Record *r) { if (tick>11500 && r->kind==ESTIMATOR_STATUS) reports_after_fault++; }
void submit_flight_motion(FlightMotion *m) { (void)m; }
void estimator_init(void) {}
void estimator_gap(uint32_t n) { gaps+=n; }
void estimator_timing(uint32_t us) { (void)us; }
bool estimator_snapshot(EskfState *x,EstimatorStatus *s) { *x=(EskfState){.q={1,0,0,0}}; *s=(EstimatorStatus){0}; return false; }
bool estimator_control_sample(EstimatorControlSample *s) { *s=(EstimatorControlSample){.state.q={1,0,0,0}}; return false; }
void flight_roll_init(void) {}
void flight_roll_fault(void) {}
void flight_roll_step(uint32_t us) { (void)us; }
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
    (void)us;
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
    motion_irq(); /* DRDY can continue even when SPI reads fail. */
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
        printf("Primary %s: %u archive-only high-g polls and %u magnetic polls after fault.\n",
               stop_interrupts ? "timeout" : "read error", archive_high_g, archive_mag);
        return 0;
    }
    CHECK(starts==4 && gaps>=2 && reports_after_fault>=10 && services_after_fault>1000);
    puts("motion recovery, HIL exclusion and continued fault telemetry checks passed");
    return 0;
}
