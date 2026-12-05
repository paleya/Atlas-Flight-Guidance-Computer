/* HIL with ATLAS_HIL_ADRC=1: the attitude + ADRC law and CFD allocation behind the HIL session,
 * and the closed-loop synthetic roll plant. Same host harness as test_hil.c. */
#include "runtime.h"
#include "hil.h"
#include "cfd.h"
#include "roll_flight.h"
#include "servo_pwm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"HIL ADRC line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint32_t tick,us,next_id=10;
static unsigned resets;
static int locks;
static bool bench_mode,pyro_armed,pyro_blocked;
static Phase phase=CALIBRATION;
static EstimatorControlSample live;
static uint16_t pwm[4];
static Record status,roll,scen,servo;
static uint32_t session;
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
void publish(Record *r) {
    if (r->kind==HIL_STATUS) status=*r;
    if (r->kind==ROLL_CONTROL) roll=*r;
    if (r->kind==HIL_TELEMETRY) scen=*r;
    if (r->kind==SERVO_OUTPUT) servo=*r;
}
/* One IMU sample per step; a keepalive every second keeps the 2 s lease. */
static bool frozen; /* The estimator stops producing samples (its time stamp no longer advances). */
static void advance(unsigned n) {
    while (n--) {
        tick++; us+=1042; if (!frozen) live.time_us=us;
        flight_roll_step(us); flight_roll_report();
        if (session && tick%1000u==0) CHECK(!strcmp(hil_request(HIL_KEEPALIVE,next_id++,session,NULL,0),"OK"));
    }
}
static void neutral(void) { for (unsigned i=0;i<4;i++) CHECK(pwm[i]==1520); }
static void pose(float angle,float rate) {
    float pitch[3]={0,ROLL_PI*0.5f,0},rotation[3]={angle,0,0},q[4],r[4];
    eskf_exp(pitch,q); eskf_exp(rotation,r); eskf_multiply(q,r,live.state.q);
    live.valid=true; live.state.bg[0]=0.01f; live.gyro_x_rad_s=0.01f+rate;
}
static void scenario(int32_t source,int32_t condition,int32_t profile,int32_t p1,int32_t p2,int32_t p3) {
    int32_t a[6]={source,condition,profile,p1,p2,p3};
    CHECK(!strcmp(hil_request(HIL_SCENARIO,next_id++,session,a,0),"OK"));
}
static void speed(int32_t mm_s,int32_t altitude_mm) {
    int32_t a[6]={mm_s,altitude_mm};
    CHECK(!strcmp(hil_request(HIL_SET,next_id++,session,a,0),"OK"));
}
static float rate(void) { return (float)roll.value[5]*1e-6f; }
static float error_deg(void) { return (float)roll.value[4]*1e-6f/ROLL_DEG; }
static float sensor_deg(void) { return (float)scen.value[5]*1e-3f; }
static float demand_deg(void) { return (float)scen.value[4]*1e-3f; }

int main(void) {
    int32_t args[6]={700000,10000,1,-1,1,-1};
    flight_roll_init();
    pyro_armed=true;
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"DISARM_FIRST")); pyro_armed=false;
    CHECK(!strcmp(hil_request(HIL_START,100,200000,args,0),"QUEUED") && hil_enabled() && pyro_blocked);
    session=100;

    /* Real IMU source (hand motion, open loop), test-flight law: stop the roll. */
    advance(6); CHECK(bench_mode && !status.value[10]); neutral();
    pose(0,0); advance(30); CHECK(roll.value[1]==1 && status.value[10]); neutral();
    pose(20*ROLL_DEG,0); advance(300);
    CHECK(roll.value[1]==1 && fabsf(error_deg()+20.0f)<0.1f && roll.value[7]==0); /* Angle is shown, not acted on. */
    neutral();
    pose(20*ROLL_DEG,0.5f); advance(300);                               /* Turning at 0.5 rad/s: oppose it. */
    CHECK(fabsf(rate()-0.5f)<1e-3f && fabsf((float)roll.value[7]*1e-6f+0.54f)<0.01f); /* -I wc p = -0.18*6*0.5. */
    CHECK(pwm[0]<1517 && pwm[1]>1523 && pwm[2]==pwm[0] && pwm[3]==pwm[1]);
    printf("real IMU, flight law, turning 0.5 rad/s, 200 m/s: moment %.3f N m, tab %.2f deg, PWM %u %u %u %u\n",
           (double)roll.value[7]*1e-6,(double)roll.value[8]*1e-6/(double)ROLL_DEG,pwm[0],pwm[1],pwm[2],pwm[3]);
    int32_t rate200=abs(roll.value[8]);
    speed(100000,700000); advance(300);
    CHECK(abs(roll.value[8])>2*rate200);                                /* Half the speed needs far more tab. */
    printf("real IMU, flight law, turning 0.5 rad/s, 100 m/s: tab %.2f deg\n",(double)roll.value[8]*1e-6/(double)ROLL_DEG);
    pose(20*ROLL_DEG,-0.5f); advance(300);
    CHECK(roll.value[7]>0 && pwm[0]>1523 && pwm[1]<1517);              /* Other way round: mirrored. */
    speed(200000,700000);
    pose(20*ROLL_DEG,0); advance(300); neutral();                       /* Stopped, still 20 deg round: neutral. */

    /* Option (condition 1 with the IMU source): stop, then hold the reference angle. */
    scenario(HIL_SOURCE_IMU,HIL_COND_NOISE,HIL_PROFILE_HOLD,0,0,0); advance(300);
    CHECK(roll.value[1]==1 && fabsf(error_deg()+20.0f)<0.1f);         /* Ahead of the reference: error -20 deg... */
    CHECK(roll.value[7]<0 && roll.value[8]<0);                          /* ...negative moment and fin command... */
    CHECK(pwm[0]<1517 && pwm[1]>1523 && pwm[2]==pwm[0] && pwm[3]==pwm[1]); /* ...direction +1 shortens its pulse. */
    CHECK(servo.value[4]<0 && servo.value[5]>0);                        /* Horn angle follows the channel direction. */
    for (unsigned i=0;i<4;i++) CHECK(abs((int)pwm[i]-(1520+(int)lroundf((float)servo.value[4+i]*1e-6f/ROLL_DEG*10.0f)))<=1);
    printf("real IMU, 20 deg ahead, 200 m/s: moment %.3f N m, tab %.2f deg, PWM %u %u %u %u\n",
           (double)roll.value[7]*1e-6,(double)roll.value[8]*1e-6/(double)ROLL_DEG,pwm[0],pwm[1],pwm[2],pwm[3]);
    int32_t at200=abs(roll.value[8]);
    speed(100000,700000); advance(300);
    CHECK(abs(roll.value[8])>2*at200);                                  /* Half the speed needs far more tab. */
    speed(200000,700000); advance(300);
    pose(0,0.5f); advance(300);                                         /* Turning at 0.5 rad/s: oppose it. */
    CHECK(fabsf(rate()-0.5f)<1e-3f && roll.value[7]<0 && pwm[0]<1520 && pwm[1]>1520);
    printf("real IMU, turning 0.5 rad/s, 200 m/s: moment %.3f N m, tab %.2f deg\n",
           (double)roll.value[7]*1e-6,(double)roll.value[8]*1e-6/(double)ROLL_DEG);
    pose(0,0); advance(300); neutral();
    pose(0,30.0f); advance(200);                                        /* Far beyond authority: capped at 10 deg. */
    CHECK(roll.value[3]);
    for (unsigned i=0;i<4;i++) CHECK(abs((int)pwm[i]-1520)==100);
    pose(0,0); advance(300);

    /* Gates: below the CFD speed range, below the envelope, estimate lost. */
    speed(30000,700000); advance(2); CHECK(hil_enabled() && !roll.value[1] && (roll.value[2]&ROLL_INHIBIT_MODEL)); neutral();
    speed(0,700000); advance(2); CHECK(!roll.value[1] && (roll.value[2]&ROLL_INHIBIT_ENVELOPE)); neutral();
    speed(200000,700000); advance(30); CHECK(roll.value[1]==1);
    live.valid=false; advance(1); neutral(); advance(1); CHECK(!hil_enabled() && status.value[11]==HIL_STOP_SENSOR);
    session=0;

    /* Closed loop on the simulated plant: stop a 5.83 rad/s spin at 200 m/s, then hold. */
    CHECK(!strcmp(hil_request(HIL_START,200,200000,args,0),"QUEUED")); session=200;
    scenario(HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,33400,0);
    advance(3); CHECK(status.value[10]==1 && fabsf(rate()-5.83f)<0.05f);
    advance(30); CHECK(roll.value[7]<-3000000 && pwm[0]<1450 && pwm[1]>1590 && pwm[2]==pwm[0] && pwm[3]==pwm[1]); /* Positive spin: large negative-roll tab. */
    printf("plant spin, first 30 ms: moment %.2f N m, PWM %u %u %u %u\n",(double)roll.value[7]*1e-6,pwm[0],pwm[1],pwm[2],pwm[3]);
    unsigned stopped=0;
    float peak=0.0f;
    for (unsigned k=0;k<6000;k++) {
        advance(1);
        if (!stopped && fabsf(rate())<=0.2f) stopped=k;
        if (stopped && fabsf(error_deg())>peak) peak=fabsf(error_deg());
    }
    CHECK(stopped && stopped<3500 && fabsf(rate())<0.02f && fabsf(error_deg())<0.2f && peak<8.0f);
    CHECK(fabsf(sensor_deg()-demand_deg())<0.2f);
    printf("plant spin 5.83 rad/s at 200 m/s: below 0.2 rad/s after %.2f s, overshoot %.2f deg, final rate %.4f rad/s, error %.3f deg\n",
           (double)stopped*1.042e-3,(double)peak,(double)rate(),(double)error_deg());

    /* Constant 0.3 N m disturbance: the observer finds it (0.3/0.18 = 1.67 rad/s^2) and cancels it. */
    scenario(HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,0,-300);
    advance(6000);
    CHECK(roll.value[1]==1 && fabsf(error_deg())<0.2f && fabsf(rate())<0.02f);
    CHECK(fabsf(hil_integral()+1.667f)<0.1f && fabsf((float)roll.value[7]*1e-6f-0.3f)<0.02f);
    printf("plant with -0.3 N m disturbance: error %.3f deg, observer %.3f rad/s^2, moment %.3f N m\n",
           (double)error_deg(),(double)hil_integral(),(double)roll.value[7]*1e-6);

    /* Step reference 0 -> 10 deg every 2 s. */
    scenario(HIL_SOURCE_SYNTHETIC,HIL_COND_CLEAN,HIL_PROFILE_STEP,10000,4000,0);
    advance(1880); CHECK(fabsf(sensor_deg())<0.3f && fabsf(demand_deg())<0.01f);
    advance(1880); CHECK(fabsf(demand_deg()-10.0f)<0.01f && fabsf(sensor_deg()-10.0f)<1.0f);
    printf("plant step to 10 deg: %.2f deg after 1.9 s\n",(double)sensor_deg());

    /* Dropout: neutral while the reading is missing, control again when it returns. */
    scenario(HIL_SOURCE_SYNTHETIC,HIL_COND_DROPOUT,HIL_PROFILE_HOLD,0,6000,0);
    advance(2600); CHECK(scen.value[6]==1 && roll.value[1]==1);
    advance(900); CHECK(hil_enabled() && scen.value[6]==0 && scen.value[7]==3 && !roll.value[1] && (roll.value[2]&ROLL_INHIBIT_ESTIMATE));
    neutral();
    advance(1100); CHECK(scen.value[6]==1 && roll.value[1]==1);
    advance(4000); CHECK(fabsf(rate())<0.05f);

    /* Lease: no keepalive for 2 s ends the session at neutral. */
    uint32_t held=session; session=0;
    advance(2100); CHECK(!hil_enabled() && !pyro_blocked && status.value[11]==HIL_STOP_TIMEOUT); neutral();
    CHECK(!strcmp(hil_request(HIL_KEEPALIVE,next_id++,held,NULL,0),"HIL_SESSION"));
    /* Flight is untouched: unknown servo directions still hold it neutral in coast. */
    phase=COAST; pose(0,0.5f); advance(50); neutral(); phase=CALIBRATION;

    /* Ride-through: a real-IMU session on the stop-the-roll law needs only the gyro. */
    CHECK(!strcmp(hil_request(HIL_START,300,100000,args,0),"QUEUED")); session=300;
    advance(6); pose(0,0); advance(30); CHECK(roll.value[1]==1 && status.value[10]);
    /* Bench dead zone: param1 of a rate-only HOLD scenario, mdeg/s. Here 2 deg/s. */
    scenario(HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,2000,0,0); advance(30);
    pose(0,1.5f*ROLL_DEG); advance(300);                              /* 1.5 deg/s: nothing commanded... */
    CHECK(roll.value[1]==1 && roll.value[7]==0 && scen.value[4]==0); neutral();
    CHECK(abs(roll.value[5]-26180)<300);                               /* ...and the reported rate is the measured one. */
    pose(0,0.5f); advance(300);                                        /* 0.5 rad/s: the law sees 0.5 minus 2 deg/s. */
    CHECK(fabsf((float)roll.value[7]*1e-6f+0.18f*6.0f*(0.5f-2.0f*ROLL_DEG))<0.01f);
    /* Rate multiplier (second field, hundredths): the law sees 10x the measured rate. */
    pose(0,0.05f); scenario(HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,1000,0); advance(30);
    advance(600);                                                      /* 0.05 rad/s by hand = 0.5 rad/s to the law. */
    CHECK(fabsf((float)roll.value[7]*1e-6f+0.54f)<0.01f && abs(roll.value[5]-50000)<300);
    pose(0,1.5f*ROLL_DEG); scenario(HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,2000,1000,0); advance(30);
    advance(300); CHECK(roll.value[7]==0); neutral(); /* Dead zone applies to the measured rate. */
    pose(0,0.05f); advance(900);                                       /* (0.05 - 2 deg/s) x 10. */
    CHECK(fabsf((float)roll.value[7]*1e-6f+0.18f*6.0f*10.0f*(0.05f-2.0f*ROLL_DEG))<0.01f);
    /* Tab-angle magnification (last field, hundredths): servos at 3x the law's command. Cap 10 deg here,
     * so the law's own limit becomes 3.33 deg. Session airspeed 100 m/s. */
    pose(0,0); scenario(HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,0,0); advance(30);
    pose(0,0.3f); advance(600);
    int32_t plain_fin=roll.value[8]; int plain_pwm=(int)pwm[0];
    pose(0,0); scenario(HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,0,300); advance(30); neutral();
    pose(0,0.3f); advance(600);
    CHECK(abs(roll.value[8]-plain_fin)<200 && roll.value[3]==0);          /* The law's command is the same... */
    CHECK(abs((1520-(int)pwm[0])-3*(1520-plain_pwm))<=2 && pwm[1]>1520);  /* ...the servo shows three times it... */
    CHECK(abs(servo.value[4]-3*plain_fin)<800);
    pose(0,30.0f); advance(300);
    CHECK(roll.value[3] && abs(abs(roll.value[8])-58178)<300);            /* ...the law limits at 10/3 deg... */
    for (unsigned i=0;i<4;i++) CHECK(abs((int)pwm[i]-1520)==100);         /* ...and the tabs stop at the 10 deg cap. */
    /* Fixed roll rate (condition 2, first field in 0.01 deg/s): +200 deg/s whatever the gyro reads. */
    pose(0,0); scenario(HIL_SOURCE_IMU,HIL_COND_SPIKES,HIL_PROFILE_HOLD,20000,0,0); advance(600);
    CHECK(roll.value[1]==1 && fabsf((float)roll.value[7]*1e-6f+0.18f*6.0f*200.0f*ROLL_DEG)<0.02f);
    CHECK(pwm[0]==1420 && pwm[1]==1620 && abs(roll.value[5])<300);        /* Opposes +roll; measured rate still reported. */
    int32_t fixed_moment=roll.value[7];
    pose(0,0.3f); advance(300); CHECK(abs(roll.value[7]-fixed_moment)<2000 && pwm[0]==1420); /* The gyro is ignored: nothing changes. */
    pose(0,0); scenario(HIL_SOURCE_IMU,HIL_COND_SPIKES,HIL_PROFILE_HOLD,-20000,0,0); advance(600);
    CHECK(abs(roll.value[7]+fixed_moment)<2000 && pwm[0]==1620 && pwm[1]==1420);          /* Mirrored for the other direction. */
    pose(0,0); scenario(HIL_SOURCE_IMU,HIL_COND_CLEAN,HIL_PROFILE_HOLD,0,0,0); advance(30); /* All bench settings off again. */
    pose(10*ROLL_DEG,0.5f); advance(300); CHECK(pwm[0]<1500 && pwm[1]>1540 && scen.value[7]==0);
    uint16_t before=pwm[0];
    live.valid=false; advance(300);                                   /* Estimator dropped out: carry on. */
    CHECK(hil_enabled() && roll.value[1]==1 && status.value[10] && abs((int)pwm[0]-(int)before)<=1 && scen.value[7]==4);
    CHECK(sensor_deg()>18.0f && sensor_deg()<20.0f);                   /* Readout keeps turning: 10 + 0.5 rad/s x 0.31 s. */
    flight_roll_fault(); CHECK(hil_enabled() && abs((int)pwm[0]-(int)before)<=1);       /* A late or missed sample: carry on. */
    us+=1042; advance(300);                                            /* One sample skipped entirely: carry on. */
    CHECK(hil_enabled() && roll.value[1]==1 && abs((int)pwm[0]-(int)before)<=1 && scen.value[11]>=1);
    live.gyro_x_rad_s=0.01f; advance(300); neutral();                  /* Stopped turning: neutral. */
    live.gyro_x_rad_s=0.51f; advance(300); CHECK(abs((int)pwm[0]-(int)before)<=1);
    frozen=true; advance(45); CHECK(hil_enabled() && abs((int)pwm[0]-(int)before)<=1);  /* No samples: hold for up to 50 ms... */
    advance(10); CHECK(!hil_enabled() && status.value[11]==HIL_STOP_SENSOR); neutral(); /* ...then fault. */
    frozen=false; session=0;
    /* Heading hold needs attitude, so it keeps the strict rule. */
    CHECK(!strcmp(hil_request(HIL_START,301,100000,args,0),"QUEUED")); session=301;
    advance(6); pose(0,0); advance(30); CHECK(roll.value[1]==1);
    scenario(HIL_SOURCE_IMU,HIL_COND_NOISE,HIL_PROFILE_HOLD,0,0,0); advance(30); CHECK(roll.value[1]==1);
    flight_roll_fault(); neutral(); advance(2); CHECK(!hil_enabled() && status.value[11]==HIL_STOP_SENSOR);
    session=0;
    CHECK(!locks);
    puts("HIL ADRC: signs, speed scaling, travel cap, gates, spin stop, disturbance rejection, step, dropout and lease checks passed");
    return 0;
}
