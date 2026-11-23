#include "pyro_service.h"
#include "pyro_hw.h"
#include "runtime.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
static PyroController controller;
static PyroInput input;
static uint32_t sensed_ms;
static Continuity senses;
static bool disarm_request;
static bool hil_inhibit;
bool pyro_hil_inhibit(bool enabled) {
    taskENTER_CRITICAL();
    if (enabled && (controller.armed || pyro_hw_busy())) { taskEXIT_CRITICAL(); return false; }
    hil_inhibit=enabled;
    pyro_disarm(&controller); disarm_request=true; /* Never restore previous arming. */
    taskEXIT_CRITICAL(); return true;
}
void pyro_sense(uint32_t ms,const Continuity *c) {
    taskENTER_CRITICAL(); senses=*c; sensed_ms=ms; taskEXIT_CRITICAL();
}
const char *pyro_command(unsigned action,unsigned ch,unsigned mode,int32_t altitude) {
    const char *result="STATE";
    taskENTER_CRITICAL();
    PyroInput now=input; now.phase=current_phase(); now.now_ms=HAL_GetTick();
    if (action==PYRO_CMD_DISARM) { pyro_disarm(&controller); disarm_request=true; result="OK"; }
    else if (hil_inhibit) result="HIL_ACTIVE";
    else if (now.phase==CALIBRATION) {
        if (action==PYRO_CMD_CONFIG) result=pyro_configure(&controller,ch,(PyroMode)mode,altitude,now.phase) ? "OK" : "DISARM_FIRST";
        if (action==PYRO_CMD_ARM) result=pyro_arm(&controller,&now) ? "OK" : "INTERLOCK";
        if (action==PYRO_CMD_FIRE) result=pyro_manual(&controller,ch,&now) ? "QUEUED" : "INTERLOCK";
    }
    taskEXIT_CRITICAL(); return result;
}
static void report(void) {
    PyroController c; PyroInput i;
    taskENTER_CRITICAL(); c=controller; i=input; taskEXIT_CRITICAL();
    unsigned populated=0,active=0;
    for (unsigned n=0;n<5;n++) {
        if (c.channel[n].mode) populated|=1u<<n;
        if (c.channel[n].stage==PYRO_PULSING) active|=1u<<n;
        Record r={.kind=(Kind)(PYRO_CHANNEL_1+n),.value={c.channel[n].mode,c.channel[n].altitude_mm,
            c.channel[n].stage,c.channel[n].attempts,i.continuity[n]}};
        publish(&r);
    }
    Record r={.kind=PYRO_STATUS,.value={c.armed,(int32_t)populated,(int32_t)active,
        i.supply_present,i.hardware_fault,(int32_t)(i.now_ms-i.sample_ms)}}; publish(&r);
}
void pyro_service_poll(void) {
        static uint32_t last_report;
        PyroInput next={.now_ms=HAL_GetTick(),.phase=current_phase(),.hardware_busy=pyro_hw_busy(),.hardware_fault=pyro_hw_fault()};
        Record r;
        next.apogee_seen=read_latest(APOGEE_REPORT,&r);
        /* Numeric pressure plausibility is not aerodynamic/static-port trust.
         * Only a fresh, qualified filtered height may establish the above-
         * threshold latch or a descending-altitude crossing. */
        uint64_t now=uptime_ms();
        if (read_latest(PRESSURE,&r) && r.value[6] && r.value[8] &&
            r.uptime_ms<=now && now-r.uptime_ms<=200u) {
            next.altitude_mm=r.value[7]; next.altitude_valid=true;
        }
        taskENTER_CRITICAL();
        next.sample_ms=sensed_ms; next.supply_present=senses.supply_present;
        memcpy(next.continuity,senses.state,sizeof next.continuity); input=next;
        bool requested_stop=disarm_request;
        bool stop=requested_stop || hil_inhibit; disarm_request=false;
        if (hil_inhibit) pyro_disarm(&controller);
        PyroAction action=pyro_step(&controller,&next);
        taskEXIT_CRITICAL();
        /* A command can preempt after action selection. Hold the task lock
         * across the final check/start, closing the disarm/start race. */
        taskENTER_CRITICAL();
        bool blocked=stop || action.stop || disarm_request || hil_inhibit;
        /* An idle HIL inhibit must not generate a new hardware edge epoch
         * every millisecond: that would permanently blank continuity ADC. */
        bool stop_hardware=blocked && (requested_stop || action.stop || disarm_request || pyro_hw_busy());
        if (!blocked && action.start_mask && controller.armed && !pyro_hw_start(action.start_mask)) {
            stop_hardware=true; pyro_disarm(&controller);
        }
        taskEXIT_CRITICAL();
        /* Only this task starts the hardware. Stop outside the critical section
         * so HAL_DMA_Abort's tick-based timeout can advance on a DMA fault. */
        if (stop_hardware) pyro_hw_stop();
        if (next.now_ms-last_report>=250 || action.start_mask || action.stop || requested_stop) { last_report=next.now_ms; report(); }
}
void PyroTask(void *unused) {
    (void)unused;
    if (ATLAS_GROUND) for (;;) { service_alive(TASK_PYRO); osDelay(500); }
    pyro_hw_init();
    for (;;) { service_alive(TASK_PYRO); pyro_service_poll(); osDelay(1); }
}
