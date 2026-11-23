#include "hil.h"
#include "cfd.h"
#include "runtime.h"
#include "pyro_service.h"
#include "FreeRTOS.h"
#include "task.h"

typedef struct {
    uint32_t session,until_ms,reference_generation;
    int32_t speed_mm_s,altitude_mm,limit_mdeg,direction[4];
    unsigned source,stop_reason;
    bool enabled,ready;
} HilSettings;
static HilSettings settings;
static RollController controller;
static bool running,interlocked;
static uint32_t applied_reference;
/* Session IDs are random, not ordered. Retain every successful START for the
 * boot instead of forgetting old leases as command reply caches rotate. A
 * bounded table fails closed when full; it never evicts a replay tombstone. */
static uint32_t used_sessions[32];
static unsigned used_count;

bool hil_enabled(void) {
    taskENTER_CRITICAL(); bool active=settings.enabled || running || interlocked; taskEXIT_CRITICAL(); return active;
}
static void end(unsigned reason) { settings.enabled=settings.ready=false; settings.stop_reason=reason; }
static bool scenario(int32_t speed,int32_t altitude) {
    return speed>=0 && speed<=320000 && altitude>=0 && altitude<=2200000;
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
            result="QUEUED";
        }
    } else if (!settings.enabled || value!=settings.session || source!=settings.source) result="HIL_SESSION";
    else if ((int32_t)(now-settings.until_ms)>=0) { end(HIL_STOP_TIMEOUT); result="HIL_EXPIRED"; }
    else if (op==HIL_SET && (!a || !scenario(a[0],a[1]))) result="RANGE";
    else if (op==HIL_SET || op==HIL_REFERENCE || op==HIL_KEEPALIVE) {
        if (op==HIL_SET) { settings.speed_mm_s=a[0]; settings.altitude_mm=a[1]; }
        if (op==HIL_REFERENCE) settings.reference_generation++;
        settings.until_ms=now+HIL_LEASE_MS; result="OK";
    }
    taskEXIT_CRITICAL(); return result;
}
void hil_reset(void) {
    taskENTER_CRITICAL();
    bool release=interlocked,was_running=running;
    end(HIL_STOP_RESET); running=interlocked=false;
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
            taskENTER_CRITICAL(); running=false; taskEXIT_CRITICAL();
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
        estimator_bench_mode(true);
        taskENTER_CRITICAL(); running=true; taskEXIT_CRITICAL();
        *out=controller.output;
        return true; /* Discard the pre-reset estimator snapshot. */
    }
    bool fresh=sample->valid && sample->time_us==us;
    if (controller.have_reference && !fresh) {
        hil_fault(); *out=controller.output; return true;
    }
    if (applied_reference!=s.reference_generation) {
        controller.have_reference=false;
        roll_neutral(&controller,ROLL_INHIBIT_REFERENCE);
        applied_reference=s.reference_generation;
    }
    if (fresh && !controller.have_reference) roll_set_reference(&controller,sample->state.q);
    RollInput input={.state=sample->state,.time_us=us,.valid=fresh,
        .gyro_x_rad_s=sample->gyro_x_rad_s,.axial_specific_force=sample->axial_specific_force,
        .use_flight_phase=true,.flight_phase=ROLL_COAST};
    /* Virtual ascending coast only in the control copy. Navigation and actual
     * flight/deployment evidence never receive synthetic position/velocity. */
    input.state.p[0]=input.state.p[1]=0.0f;
    input.state.p[2]=-(float)s.altitude_mm*0.001f;
    input.state.v[0]=input.state.v[1]=0.0f;
    input.state.v[2]=-(float)s.speed_mm_s*0.001f;
    roll_step(&controller,&input);
    taskENTER_CRITICAL(); settings.ready=fresh && controller.have_reference; taskEXIT_CRITICAL();
    *out=controller.output;
    return true;
}
void hil_report(void) {
    taskENTER_CRITICAL(); HilSettings s=settings; taskEXIT_CRITICAL();
    int32_t remaining=(int32_t)(s.until_ms-HAL_GetTick());
    Record r={.kind=HIL_STATUS,.value={s.enabled,(int32_t)s.session,s.speed_mm_s,s.altitude_mm,s.limit_mdeg,
        s.direction[0],s.direction[1],s.direction[2],s.direction[3],s.enabled && remaining>0 ? remaining : 0,
        s.ready,(int32_t)s.stop_reason}};
    publish(&r);
}
float hil_integral(void) { return controller.integral; }
