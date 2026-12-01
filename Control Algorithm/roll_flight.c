#include "roll_flight.h"
#include "roll.h"
#include "cfd.h"
#include "hil.h"
#include "onboard.h"
#include "runtime.h"
#include "servo_pwm.h"
#include "FreeRTOS.h"
#include "task.h"
#include <limits.h>
#include <math.h>

static RollController controller;
static FinCfd model;
static struct { unsigned channel; float angle; uint32_t until; bool pending; } bench;
static float bench_angles[4];
static uint32_t bench_us;
static RollOutput hil_output;
static bool hil_selected;
static RollOutput *actuator_output(void) { return hil_selected ? &hil_output : &controller.output; }
bool flight_servo_request(unsigned ch,int32_t md,unsigned duration) {
    Phase phase=current_phase();
    if (hil_enabled() || (phase!=CALIBRATION && phase!=LANDED) || ch<3 || ch>6 || md< -30000 || md>30000 || !duration || duration>2000) return false;
    taskENTER_CRITICAL();
    bench.channel=ch-3; bench.angle=(float)md*(ROLL_DEG*0.001f); bench.until=HAL_GetTick()+duration; bench.pending=true;
    taskEXIT_CRITICAL(); return true;
}

void flight_roll_init(void) {
    hil_reset(); hil_selected=false;
    bench.pending=false; bench_us=0;
    for (unsigned i=0;i<4;i++) bench_angles[i]=0.0f;
    RollConfig cfg; roll_default_config(&cfg); cfd_defaults(&model);
    cfg.inverse=cfd_roll_inverse; cfg.model=&model;
    static const int direction[4]={0,0,0,0}; /* PCB PWM3, PWM4, PWM5, PWM6 */
    for (unsigned i=0;i<4;i++) cfg.channel[i].direction=direction[i];
    /* Bench calibration point, in PCB PWM3,4,5,6 order:
     * cfg.channel[i].direction = +1 or -1 after verifying positive body-X roll.
     * User confirmed 1:1 links and +/-30deg fins; those are the defaults.
     * Flight and HIL share the approved neutral-relative mirrored CFD model.
     * Negative moment requests use the positive branch with the sign reversed.
     * Unknown burn time: constant 0.18 kg m^2, no invented burnout timer. */
    roll_init(&controller,&cfg);
    servo_pwm_init(); servo_pwm_neutral();
}
void flight_roll_step(uint32_t sample_us) {
    EstimatorControlSample sample;
    estimator_control_sample(&sample);
    hil_selected=hil_step(sample_us,&sample,&controller.config,&hil_output);
    if (hil_selected) {
        taskENTER_CRITICAL(); bench.pending=false; taskEXIT_CRITICAL();
        flight_actuator_service(sample_us); return;
    }
    /* Unaligned Calibration may still use explicit bench commands, but a
     * latched numerical/saturation/timing fault must revoke its old lease. */
    if (sample.faulted) flight_roll_fault();
    Phase phase=current_phase();
    if (sample.valid && phase==ON_PAD && !controller.have_reference)
        roll_set_reference(&controller,sample.state.q);
    model.have_pad_msl=sample.have_pad_msl; model.pad_msl_m=sample.pad_msl_m;
    RollInput input={.state=sample.state,.time_us=sample_us,
        .gyro_x_rad_s=sample.gyro_x_rad_s,.axial_specific_force=sample.axial_specific_force,
        .valid=sample.valid && sample.time_us==sample_us,.pad_armed=phase==ON_PAD,
        .terminate=phase==APOGEE || phase==DESCENT || phase==LANDED || phase==RECOVERED,
        .burnout=phase==COAST,.use_flight_phase=true,
        .flight_phase=phase==COAST ? ROLL_COAST : phase==BOOST ? ROLL_BOOST :
            (phase==CALIBRATION || phase==ON_PAD) ? ROLL_PAD : ROLL_APOGEE_DESCENT};
    roll_step(&controller,&input);
    flight_actuator_service(sample_us);
}
void flight_actuator_service(uint32_t us) {
    RollOutput *output=actuator_output();
    Phase phase=current_phase(); float angle=0.0f; unsigned channel=0;
    taskENTER_CRITICAL();
    if ((phase!=CALIBRATION && phase!=LANDED) || (int32_t)(HAL_GetTick()-bench.until)>=0) bench.pending=false;
    bool manual=bench.pending;
    if (manual) { angle=bench.angle; channel=bench.channel; }
    taskEXIT_CRITICAL();
    float dt=fminf((float)(us-bench_us)*1e-6f,0.02f); bench_us=us;
    if (manual) {
        for (unsigned i=0;i<4;i++) {
            float target=i==channel ? angle : 0.0f, delta=target-bench_angles[i];
            bench_angles[i]+=fmaxf(-6.98f*dt,fminf(6.98f*dt,delta));
            output->servo[i]=bench_angles[i]; output->clamped[i]=target;
            output->pwm_us[i]=(uint16_t)(1520.0f+(500.0f/ROLL_SERVO_LIMIT)*bench_angles[i]+0.5f);
        }
    } else for (unsigned i=0;i<4;i++) bench_angles[i]=0.0f;
    servo_pwm_enable(manual || (phase!=LANDED && phase!=RECOVERED));
    servo_pwm_write(output->pwm_us,us);
}
void flight_roll_fault(void) {
    if (hil_ride_through()) return; /* Rate-only HIL session: counted there, outputs kept. */
    taskENTER_CRITICAL(); bench.pending=false; taskEXIT_CRITICAL();
    for (unsigned i=0;i<4;i++) bench_angles[i]=0.0f;
    hil_fault(); hil_selected=false;
    roll_neutral(&controller,ROLL_INHIBIT_ESTIMATE); servo_pwm_neutral();
}
bool flight_roll_on_pad(void) { return controller.output.phase==ROLL_PAD; }
static int32_t scaled(float f,float scale) {
    f*=scale;
    if (!isfinite(f)) return 0;
    if (f>=2147483520.0f) return INT32_MAX;
    if (f<=-2147483648.0f) return INT32_MIN;
    return (int32_t)f;
}
void flight_roll_report(void) {
    const RollOutput *o=actuator_output();
    Record r={.kind=ROLL_CONTROL,.value={o->phase,o->active,(int32_t)o->inhibit,o->saturated,
        scaled(o->error_rad,1000000.0f),scaled(o->rate_rad_s,1000000.0f),
        scaled(o->acceleration_rad_s2,1000.0f),scaled(o->moment_nm,1000000.0f),
        scaled(o->fin_rad,1000000.0f),scaled(hil_selected ? hil_integral() : controller.integral,1000000.0f),
        o->model_result,(int32_t)servo_pwm_timeouts()}};
    publish(&r);
    r=(Record){.kind=SERVO_OUTPUT};
    for (unsigned i=0;i<4;i++) {
        r.value[i]=o->pwm_us[i]; r.value[4+i]=scaled(o->servo[i],1000000.0f);
        r.value[8+i]=scaled(o->clamped[i],1000000.0f);
    }
    publish(&r);
    hil_report();
}
