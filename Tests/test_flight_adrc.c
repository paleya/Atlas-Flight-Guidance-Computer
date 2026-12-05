/* Flight path on the ADRC law (ATLAS_HIL_ADRC=1, ATLAS_FLIGHT_ADRC=1): active only in coast, with the
 * measured servo directions; neutral on the pad, in boost and after apogee; and the law is handed back
 * to flight after a HIL session has used it. Same host harness as test_hil.c. */
#include "runtime.h"
#include "hil.h"
#include "cfd.h"
#include "roll_flight.h"
#include "servo_pwm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"flight ADRC line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint32_t tick,us;
static int locks;
static bool pyro_blocked;
static Phase phase=CALIBRATION;
static EstimatorControlSample live;
static uint16_t pwm[4];
static Record status,roll;
uint32_t HAL_GetTick(void) { return tick; }
Phase current_phase(void) { return phase; }
void taskENTER_CRITICAL(void) { locks++; }
void taskEXIT_CRITICAL(void) { CHECK(locks>0); locks--; }
bool pyro_hil_inhibit(bool on) { pyro_blocked=on; return true; }
void estimator_bench_mode(bool on) { (void)on; live.valid=false; }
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
/* Estimator sample: nose up, roll rate, height above the pad and upward speed. */
static void fly(float rate,float height,float up) {
    float pitch[3]={0,ROLL_PI*0.5f,0};
    eskf_exp(pitch,live.state.q);
    live.valid=true; live.faulted=false; live.state.bg[0]=0.01f; live.gyro_x_rad_s=0.01f+rate;
    live.state.p[2]=-height; live.state.v[2]=-up;
    live.have_pad_msl=true; live.pad_msl_m=300.0f;
}

int main(void) {
    flight_roll_init();
    /* Calibration and pad: neutral whatever the roll rate. The pad sets the reference. */
    fly(0.5f,0,0); advance(100); neutral(); CHECK(roll.value[1]==0);
    phase=ON_PAD; advance(100); neutral(); CHECK(roll.value[1]==0);
    /* Boost: neutral. */
    phase=BOOST; fly(0.5f,80,100); advance(200); neutral(); CHECK(roll.value[1]==0);
    /* Coast without a known pad height: neutral (the CFD needs height above sea level). */
    phase=COAST; fly(0.5f,400,150); live.have_pad_msl=false; advance(100); neutral(); CHECK(roll.value[2]&ROLL_INHIBIT_MODEL);
    /* Coast: the law is live. A positive roll rate gets a negative moment; with direction -1 that
     * lengthens every pulse, all four alike. */
    fly(0.5f,400,150); advance(40);
    CHECK(roll.value[1]==1 && roll.value[0]==ROLL_COAST && roll.value[7]<-400000);
    CHECK(pwm[0]>1523 && pwm[1]==pwm[0] && pwm[2]==pwm[0] && pwm[3]==pwm[0]);
    printf("coast, 150 m/s, turning 0.5 rad/s, after 40 ms: moment %.2f N m, tab %.2f deg, pulse %u us\n",
           (double)roll.value[7]*1e-6,(double)roll.value[8]*1e-6/(double)ROLL_DEG,pwm[0]);
    fly(-0.5f,400,150); advance(40); CHECK(roll.value[7]>400000 && pwm[0]<1517);
    /* A roll it cannot stop (the bench): the disturbance observer keeps adding until the 10 deg limit. */
    fly(3.0f,400,150); advance(3000); CHECK(roll.value[3] && pwm[0]==1620 && pwm[3]==1620);
    /* Too slow for the CFD, descending, and after apogee: neutral. */
    fly(0.5f,400,30); advance(20); neutral(); CHECK(roll.value[1]==0);
    fly(0.5f,400,150); advance(40); CHECK(roll.value[1]==1);
    fly(0.5f,400,-10); advance(20); neutral();
    phase=DESCENT; fly(0.5f,300,-20); advance(100); neutral(); CHECK(roll.value[1]==0);
    /* A HIL session uses the law in Calibration; afterwards flight takes it back. */
    phase=CALIBRATION; fly(0,0,0); advance(10);
    int32_t args[6]={700000,10000,-1,-1,-1,-1};
    CHECK(!strcmp(hil_request(HIL_START,50,200000,args,0),"QUEUED"));
    advance(6); fly(0.5f,0,0); advance(300); CHECK(hil_enabled() && roll.value[1]==1 && pwm[0]>1523);
    CHECK(!strcmp(hil_request(HIL_STOP,51,0,NULL,0),"OK")); advance(2); CHECK(!hil_enabled()); neutral();
    fly(0,0,0); phase=ON_PAD; advance(50); neutral();
    phase=COAST; fly(0.5f,400,150); advance(60);
    CHECK(roll.value[1]==1 && roll.value[7]<-400000 && pwm[0]>1523 && pwm[1]==pwm[0]);
    CHECK(!locks);
    puts("Flight ADRC: neutral outside coast, live in coast with the measured directions, 10 deg limit, law returned after HIL");
    return 0;
}
