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
static Record status,roll;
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
void publish(Record *r) { if (r->kind==HIL_STATUS) status=*r; if (r->kind==ROLL_CONTROL) roll=*r; }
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
    for (unsigned i=0;i<28;i++) {
        CHECK(!strcmp(hil_request(HIL_START,1000+i,200000,args,0),"QUEUED"));
        CHECK(!strcmp(hil_request(HIL_STOP,2000+i,0,NULL,0),"OK")); advance(1);
    }
    CHECK(!strcmp(hil_request(HIL_START,3000,200000,args,0),"HIL_SESSION_LIMIT"));
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"RANGE"));
    CHECK(!hil_enabled() && !pyro_blocked); neutral();
    CHECK(!locks);
    puts("HIL live feedback, symmetry, scenario scaling, reference, lease/wrap, phase/fault and isolation checks passed");
}
