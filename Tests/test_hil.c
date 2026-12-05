#include "runtime.h"
#include "hil.h"
#include "cfd.h"
#include "roll_flight.h"
#include "servo_pwm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"HIL line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint32_t tick,us;
static unsigned resets;
static int locks;
static bool bench_mode,pyro_armed,pyro_blocked;
static Phase phase=CALIBRATION;
static EstimatorControlSample live;
static uint16_t pwm[4];
static Record status,roll,scen;
uint32_t HAL_GetTick(void) { return tick; }
Phase current_phase(void) { return phase; }
void taskENTER_CRITICAL(void) { locks++; }
void taskEXIT_CRITICAL(void) { CHECK(locks>0); locks--; }
bool pyro_hil_inhibit(bool on) { if (on && pyro_armed) return false; pyro_blocked=on; return true; }
void estimator_bench_mode(bool on) { bench_mode=on; live.valid=false; resets++; }
bool estimator_control_sample(EstimatorControlSample *s) { *s=live; return live.valid; }
void servo_pwm_init(void) {}
void servo_pwm_neutral(void) { for (unsigned i=0;i<4;i++) pwm[i]=1520; }
void servo_pwm_enable(bool on) { (void)on; }
void servo_pwm_write(const uint16_t p[4],uint32_t stamp) { (void)stamp; memcpy(pwm,p,sizeof pwm); }
uint32_t servo_pwm_timeouts(void) { return 0; }
void publish(Record *r) { if (r->kind==HIL_STATUS) status=*r; if (r->kind==ROLL_CONTROL) roll=*r; if (r->kind==HIL_TELEMETRY) scen=*r; }
static void advance(unsigned n) {
    while (n--) { tick++; us+=1042; live.time_us=us; flight_roll_step(us); flight_roll_report(); }
}
static void neutral(void) { for (unsigned i=0;i<4;i++) CHECK(pwm[i]==1520); }
static void pose(float angle) {
    float pitch[3]={0,ROLL_PI*0.5f,0},rotation[3]={angle,0,0},q[4],r[4];
    eskf_exp(pitch,q); eskf_exp(rotation,r); eskf_multiply(q,r,live.state.q);
    live.valid=true; live.gyro_x_rad_s=0.01f; live.state.bg[0]=0.01f;
    live.state.p[2]=123.0f; /* Must never be overwritten by scenario injection. */
}
int main(void) {
    float positive,negative,zero;
    CHECK(cfd_roll_inverse_msl(NULL,0.2f,700,200,&positive)==ROLL_MODEL_OK);
    CHECK(cfd_roll_inverse_msl(NULL,-0.2f,700,200,&negative)==ROLL_MODEL_OK);
    CHECK(fabsf(positive+negative)<1e-7f && positive>0);
    CHECK(cfd_roll_inverse_msl(NULL,0,700,200,&zero)==ROLL_MODEL_OK && zero==0);
    float c[5]; CHECK(cfd_my_coefficients(200,700,c));
    CHECK(fabsf(fabsf(cfd_polynomial(c,positive/ROLL_DEG)-c[0])-0.2f)<1e-4f);
    CHECK(cfd_roll_inverse_msl(NULL,10000,700,200,&positive)==ROLL_MODEL_LIMITED && fabsf(positive-30*ROLL_DEG)<1e-6f);
    CHECK(cfd_roll_inverse_msl(NULL,0.2f,50,200,&positive)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse_msl(NULL,0.2f,700,49,&positive)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse_msl(NULL,NAN,700,200,&positive)==ROLL_MODEL_INVALID);
    FinCfd flight; cfd_defaults(&flight);
    CHECK(cfd_roll_inverse(&flight,0.2f,700,200,&positive)==ROLL_MODEL_NOT_READY);
    int32_t args[6]={700000,10000,1,-1,1,-1};
    flight_roll_init();
    pyro_armed=true;
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"DISARM_FIRST")); pyro_armed=false;
    args[2]=0; CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"RANGE")); args[2]=1;
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"QUEUED") && hil_enabled() && pyro_blocked);
    CHECK(!flight_servo_request(3,1000,1000));
    advance(1); CHECK(bench_mode && resets==1); neutral();
    advance(5); CHECK(!status.value[10]); neutral(); /* Wait for real alignment. */
    pose(0); advance(3); CHECK(roll.value[1]==1 && status.value[10] && phase==CALIBRATION); neutral();
    pose(2*ROLL_DEG); advance(150);
    CHECK(pwm[0]<1520 && pwm[1]>1520 && pwm[2]==pwm[0] && pwm[3]==pwm[1]);
    CHECK(abs(roll.value[8])<=174533 && live.state.p[2]==123.0f && live.state.v[2]==0.0f);
    int32_t scenario[6]={150000,700000};
    CHECK(!strcmp(hil_request(HIL_SET,101,100,scenario,0),"OK")); advance(100);
    int32_t low_speed=abs(roll.value[8]);
    scenario[0]=300000; CHECK(!strcmp(hil_request(HIL_SET,102,100,scenario,0),"OK")); advance(100);
    CHECK(abs(roll.value[8])<low_speed && abs(roll.value[8])>0);
    /* Trip the altitude and speed gates separately from the same active state. */
    const struct { int32_t speed,altitude,inhibit; } trips[]={
        {scenario[0],0,ROLL_INHIBIT_MODEL}, {0,scenario[1],ROLL_INHIBIT_ENVELOPE}
    };
    for (unsigned i=0;i<sizeof trips/sizeof trips[0];i++) {
        CHECK(roll.value[1] && hil_integral()!=0.0f);
        int32_t changed[6]={trips[i].speed,trips[i].altitude};
        CHECK(!strcmp(hil_request(HIL_SET,200+2*i,100,changed,0),"OK"));
        advance(1);
        CHECK(hil_enabled() && !roll.value[1] && (roll.value[2]&trips[i].inhibit));
        CHECK(hil_integral()==0.0f);
        neutral();
        CHECK(!strcmp(hil_request(HIL_SET,201+2*i,100,scenario,0),"OK"));
        advance(2);
    }
    CHECK(!strcmp(hil_request(HIL_REFERENCE,103,100,NULL,0),"OK")); advance(3); neutral();
    live.gyro_x_rad_s=0.21f; advance(30);
    CHECK(abs(roll.value[5]-200000)<=1 && pwm[0]<1520 && pwm[1]>1520);
    live.gyro_x_rad_s=0.01f; advance(30); neutral();
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,104,100,NULL,1),"HIL_SESSION"));
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,105,99,NULL,0),"HIL_SESSION"));
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,106,100,NULL,0),"OK"));
    tick+=HIL_LEASE_MS; advance(1); CHECK(!hil_enabled() && !bench_mode && !pyro_blocked); neutral();
    CHECK(status.value[11]==HIL_STOP_TIMEOUT);
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,107,100,NULL,0),"HIL_SESSION"));
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"RANGE")); /* Old START cannot resurrect the last session. */
    /* STOP before motion consumes START still releases the deployment interlock. */
    CHECK(!strcmp(hil_request(HIL_START,110,200000,args,0),"QUEUED"));
    CHECK(!strcmp(hil_request(HIL_STOP,111,0,NULL,1),"OK")); advance(1); CHECK(!pyro_blocked && !hil_enabled());
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"RANGE")); /* Earlier sessions also remain tombstoned. */
    tick=UINT32_MAX-500u;
    CHECK(!strcmp(hil_request(HIL_START,120,200000,args,0),"QUEUED")); advance(1); pose(0); advance(3);
    tick+=1000; advance(1); CHECK(hil_enabled());
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,121,120,NULL,0),"OK"));
    pose(0.5f); advance(100); CHECK(roll.value[3]);
    for (unsigned i=0;i<4;i++) CHECK(abs((int)pwm[i]-1520)<=100); /* 10 degree horn travel. */
    live.valid=false; advance(1); neutral(); advance(1); CHECK(!hil_enabled() && status.value[11]==HIL_STOP_SENSOR);
    CHECK(!strcmp(hil_request(HIL_START,130,200000,args,0),"QUEUED")); advance(1); pose(0); advance(3);
    phase=ON_PAD; advance(1); CHECK(!hil_enabled() && status.value[11]==HIL_STOP_PHASE); neutral();
    CHECK(!strcmp(hil_request(HIL_START,131,200000,args,0),"STATE"));
    phase=COAST; advance(2); neutral(); /* Normal flight still requires measured servo signs. */
    phase=CALIBRATION;
    /* Extended hardware HITL scenarios: synthetic sensor faults & angle profiles. */
    CHECK(!strcmp(hil_request(HIL_START,4000,200000,args,0),"QUEUED"));
    int32_t sc_clean[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4001,4000,sc_clean,0),"OK"));
    advance(1);
    CHECK(hil_enabled() && status.value[10]==1);
    advance(1920); /* ~2.0s into clean synthetic sine wave */
    int32_t clean_sensor_2s=scen.value[5];
    int32_t clean_fin_2s=roll.value[8];
    CHECK(scen.value[1]==HIL_SOURCE_SYNTHETIC && scen.value[4]==0 && scen.value[6]==1 && abs(clean_sensor_2s)>5000);
    CHECK(pwm[0]!=1520);

    /* Repeatability check: restarting clean synthetic produces identical output at 2.0s. */
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4002,4000,sc_clean,0),"OK"));
    advance(1);
    advance(1920);
    CHECK(scen.value[5]==clean_sensor_2s && roll.value[8]==clean_fin_2s);

    /* Added noise differs from clean baseline. */
    int32_t sc_noise[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_NOISE,HIL_PROFILE_HOLD,0,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4003,4000,sc_noise,0),"OK"));
    advance(100);
    CHECK(scen.value[7]==1);

    /* Isolated spikes: spike at ~2.05s, then back to clean after spike. */
    int32_t sc_spikes[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_SPIKES,HIL_PROFILE_HOLD,0,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4004,4000,sc_spikes,0),"OK"));
    advance(1968); /* ~2.05s: inside [2000, 2120) ms spike window */
    CHECK(scen.value[7]==2 && scen.value[5]>clean_sensor_2s+15000);
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4020,4000,NULL,0),"OK"));
    advance(200); /* ~2.26s: after spike window */
    CHECK(scen.value[7]==0);

    /* Temporary dropout: neutral fins while missing, then resume when valid readings return. */
    int32_t sc_drop[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_DROPOUT,HIL_PROFILE_HOLD,0,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4005,4000,sc_drop,0),"OK"));
    advance(1500); CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4021,4000,NULL,0),"OK"));
    advance(1000); /* ~2.6s: valid before dropout */
    CHECK(hil_enabled() && scen.value[6]==1 && roll.value[1]==1 && pwm[0]!=1520);
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4022,4000,NULL,0),"OK"));
    advance(960); /* ~3.6s: inside [3000, 4200) ms dropout window */
    CHECK(hil_enabled() && scen.value[6]==0 && scen.value[7]==3);
    CHECK(roll.value[1]==0 && (roll.value[2]&ROLL_INHIBIT_ESTIMATE));
    neutral();
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4023,4000,NULL,0),"OK"));
    advance(1000); /* ~4.6s: valid readings resumed */
    CHECK(hil_enabled() && scen.value[6]==1 && roll.value[1]==1 && pwm[0]!=1520);

    /* Combined noise, spikes, and dropouts. */
    int32_t sc_mixed[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_MIXED,HIL_PROFILE_HOLD,0,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4006,4000,sc_mixed,0),"OK"));
    advance(1500); CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4024,4000,NULL,0),"OK"));
    advance(1860); /* ~3.5s: dropout in mixed mode */
    CHECK(hil_enabled() && scen.value[6]==0);
    neutral();
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4025,4000,NULL,0),"OK"));
    advance(1000); /* ~4.5s: resumed with noise */
    CHECK(hil_enabled() && scen.value[6]==1 && roll.value[1]==1);

    /* Angle profiles: Hold, Step, Ramp, Sine with fixed controller settings. */
    int32_t sc_hold[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_HOLD,15000,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4007,4000,sc_hold,0),"OK"));
    advance(10); CHECK(scen.value[4]==15000);

    int32_t sc_step[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_STEP,20000,4000,-5000};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4008,4000,sc_step,0),"OK"));
    advance(500); CHECK(scen.value[4]==-5000);
    advance(1000); CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4026,4000,NULL,0),"OK"));
    advance(1000); CHECK(scen.value[4]==15000);

    int32_t sc_ramp[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_RAMP,15000,0,10000};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4009,4000,sc_ramp,0),"OK"));
    advance(720); /* ~0.75s at 10 deg/s -> ~7.5 deg */
    CHECK(scen.value[4]>6500 && scen.value[4]<8500);
    advance(720); /* ~1.5s -> peak 15 deg */
    CHECK(scen.value[4]>14000 && scen.value[4]<=15000);

    int32_t sc_sine[6]={HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_SINE,20000,4000,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4010,4000,sc_sine,0),"OK"));
    advance(960); /* ~1.0s = T/4 -> +20 deg */
    CHECK(scen.value[4]>19000 && scen.value[4]<=20000);
    advance(1000); CHECK(!strcmp(hil_request(HIL_KEEPALIVE,4027,4000,NULL,0),"OK"));
    advance(920); /* ~3.0s = 3T/4 -> -20 deg */
    CHECK(scen.value[4]<-19000 && scen.value[4]>=-20000);

    /* Switching back to Real IMU still enforces real IMU alignment and fault-on-missing. */
    int32_t sc_imu[6]={HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,0,0};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,4011,4000,sc_imu,0),"OK"));
    live.valid=false; advance(2); CHECK(!status.value[10]); neutral();
    pose(0); advance(3); CHECK(status.value[10] && roll.value[1]==1);
    live.valid=false; advance(1); neutral(); advance(1); CHECK(!hil_enabled() && status.value[11]==HIL_STOP_SENSOR);

    CHECK(!locks);
    for (unsigned i=0;i<27;i++) {
        CHECK(!strcmp(hil_request(HIL_START,1000+i,200000,args,0),"QUEUED"));
        CHECK(!strcmp(hil_request(HIL_STOP,2000+i,0,NULL,0),"OK")); advance(1);
    }
    CHECK(!strcmp(hil_request(HIL_START,3000,200000,args,0),"HIL_SESSION_LIMIT"));
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"RANGE"));
    CHECK(!hil_enabled() && !pyro_blocked); neutral();

    puts("HIL live feedback, symmetry, scenario scaling, reference, lease/wrap, phase/fault and isolation checks passed");
}
