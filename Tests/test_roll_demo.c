/* Standalone roll demonstration image (ATLAS_HIL_ADRC=1, ATLAS_ROLL_DEMO=1): switch SW2 starts and
 * stops the session, it needs no keepalive, and it keeps the HIL interlocks. Same host harness as test_hil.c. */
#include "runtime.h"
#include "hil.h"
#include "cfd.h"
#include "roll_flight.h"
#include "servo_pwm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"roll demo line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
extern bool roll_demo_switch_host;
static uint32_t tick,us;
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
void estimator_bench_mode(bool on) { bench_mode=on; live.valid=false; }
bool estimator_control_sample(EstimatorControlSample *s) { *s=live; return live.valid; }
void servo_pwm_init(void) {}
void servo_pwm_neutral(void) { for (unsigned i=0;i<4;i++) pwm[i]=1520; }
void servo_pwm_enable(bool on) { (void)on; }
void servo_pwm_write(const uint16_t p[4],uint32_t stamp) { (void)stamp; memcpy(pwm,p,sizeof pwm); }
uint32_t servo_pwm_timeouts(void) { return 0; }
static unsigned beeps;
void buzzer_request(unsigned hz,unsigned duration_ms) { (void)hz; (void)duration_ms; beeps++; }
void publish(Record *r) {
    if (r->kind==HIL_STATUS) status=*r;
    if (r->kind==ROLL_CONTROL) roll=*r;
    if (r->kind==HIL_TELEMETRY) scen=*r;
}
static bool frozen;
static void advance(unsigned n) {
    while (n--) { tick++; us+=1042; if (!frozen) live.time_us=us; flight_roll_step(us); flight_roll_report(); }
}
static void neutral(void) { for (unsigned i=0;i<4;i++) CHECK(pwm[i]==1520); }
static void pose(float rate) {
    float pitch[3]={0,ROLL_PI*0.5f,0};
    eskf_exp(pitch,live.state.q);
    live.valid=true; live.state.bg[0]=0.01f; live.gyro_x_rad_s=0.01f+rate;
}
static void sw(bool on) { roll_demo_switch_host=on; advance(150); } /* Past the 100 ms debounce. */

int main(void) {
    flight_roll_init();
    /* Powered on with the switch already on: nothing moves, however long. */
    roll_demo_switch_host=true; advance(9000); CHECK(!hil_enabled() && !pyro_blocked); neutral();
    /* Off, then on, while deployment is armed: refused, and on again needs off first. */
    pyro_armed=true; sw(false); sw(true); advance(2000); CHECK(!hil_enabled() && !pyro_blocked); neutral();
    pyro_armed=false; advance(4000); CHECK(!hil_enabled());
    /* Off, then on: the session starts with the built-in settings. A short bounce does nothing. */
    sw(false); roll_demo_switch_host=true; advance(40); roll_demo_switch_host=false; advance(200); CHECK(!hil_enabled());
    sw(true);
    CHECK(hil_enabled() && pyro_blocked && bench_mode && status.value[0]==1);
    CHECK(status.value[2]==200000 && status.value[4]==30000 && status.value[5]==-1 && status.value[8]==-1);
    neutral();
    /* Live at once on the gyro alone (offset learned while the switch was off): no wait for the
     * estimator, which has not aligned. One beep says so. */
    CHECK(beeps==1 && !live.valid);
    advance(30); CHECK(status.value[10]==1 && roll.value[1]==1 && scen.value[7]==4); neutral();
    live.gyro_x_rad_s=5.0f*ROLL_DEG; advance(600); CHECK(pwm[0]>1520+150 && pwm[1]==pwm[0]);
    live.gyro_x_rad_s=0.0f; advance(600); neutral();
    pose(0); advance(100); CHECK(status.value[10]==1 && roll.value[1]==1 && scen.value[7]==0); neutral(); /* Estimator aligned: used. */
    CHECK(scen.value[8]==1000 && scen.value[9]==2000);                 /* Dead zone 1 deg/s, rate x20. */
    /* No laptop, no keepalive: still running after 10 s. */
    advance(10000); CHECK(hil_enabled() && roll.value[1]==1); neutral();
    /* Under the dead zone: nothing. 5 deg/s by hand = 80 deg/s to the law; servos at x10 its angle. */
    pose(0.5f*ROLL_DEG); advance(600); neutral();
    pose(5.0f*ROLL_DEG); advance(600);
    float law_deg=(float)roll.value[8]*1e-6f/ROLL_DEG;
    CHECK(fabsf((float)roll.value[7]*1e-6f+0.18f*6.0f*80.0f*ROLL_DEG)<0.02f && law_deg<-1.5f && law_deg>-3.0f);
    CHECK(abs(((int)pwm[0]-1520)-(int)lroundf(-law_deg*100.0f))<=3);   /* Direction -1: +roll lengthens the pulse; x10 = 100 us/deg. */
    CHECK(pwm[1]==pwm[0] && pwm[2]==pwm[0] && pwm[3]==pwm[0]);
    printf("demo, 5 deg/s by hand: law %.2f deg, pulse %u us (tabs %.1f deg)\n",(double)law_deg,pwm[0],((double)pwm[0]-1520.0)/10.0);
    pose(20.0f*ROLL_DEG); advance(600);                                /* Law at its 3 deg limit, tabs at the 30 deg cap. */
    CHECK(roll.value[3] && pwm[0]==1820);
    pose(-20.0f*ROLL_DEG); advance(600); CHECK(pwm[0]==1220);
    /* Switch off while deflected: neutral at once, deployment inhibit released. */
    sw(false); CHECK(!hil_enabled() && !pyro_blocked && status.value[11]==HIL_STOP_OPERATOR); neutral();
    advance(5000); CHECK(!hil_enabled()); neutral();
    /* On again: running again. The estimator dropping out does not stop it. */
    sw(true); CHECK(hil_enabled()); pose(0); advance(100); CHECK(roll.value[1]==1);
    live.valid=false; live.gyro_x_rad_s=0.01f+20.0f*ROLL_DEG; advance(600); CHECK(hil_enabled() && pwm[0]==1820);
    /* Sensor stop (no samples at all): neutral, and it stays off until the switch is cycled. */
    live.gyro_x_rad_s=0.01f; frozen=true; advance(80); frozen=false;
    CHECK(!hil_enabled() && status.value[11]==HIL_STOP_SENSOR); neutral();
    advance(8000); CHECK(!hil_enabled()); neutral();
    sw(false); sw(true); CHECK(hil_enabled()); pose(0); advance(100); CHECK(roll.value[1]==1);
    /* Leaving Calibration ends it; back in Calibration it still needs the switch cycled. */
    phase=ON_PAD; advance(2); CHECK(!hil_enabled() && !pyro_blocked && status.value[11]==HIL_STOP_PHASE); neutral();
    sw(false); sw(true); advance(3000); CHECK(!hil_enabled()); neutral();
    phase=CALIBRATION; advance(4000); CHECK(!hil_enabled());
    sw(false); sw(true); CHECK(hil_enabled());
    /* A commanded stop from a laptop: off until the switch is cycled. */
    CHECK(!strcmp(hil_request(HIL_STOP,9,0,NULL,3),"OK")); advance(2); CHECK(!hil_enabled() && !pyro_blocked); neutral();
    advance(20000); CHECK(!hil_enabled()); neutral();
    sw(false); sw(true); CHECK(hil_enabled());
    sw(false); CHECK(!hil_enabled()); neutral();
    /* A gyro that reads 3 deg/s at rest: learned while off, removed when on. */
    live.valid=false; live.gyro_x_rad_s=3.0f*ROLL_DEG; advance(1500);
    sw(true); advance(600); CHECK(hil_enabled() && roll.value[1]==1 && abs(roll.value[5])<2000); neutral();
    live.gyro_x_rad_s=(3.0f+5.0f)*ROLL_DEG; advance(600); CHECK(pwm[0]>1520+150);
    sw(false); neutral();
    /* Rolled while the switch is off: that is not rest, so the earlier offset is kept. */
    for (unsigned i=0;i<1500;i++) { live.gyro_x_rad_s=(3.0f+((i/100u)%2u ? 6.0f : -6.0f))*ROLL_DEG; advance(1); }
    live.gyro_x_rad_s=3.0f*ROLL_DEG; sw(true); advance(600); CHECK(roll.value[1]==1); neutral();
    sw(false);
    CHECK(!locks);
    puts("Roll demo: switch start and stop, no start with the switch left on, interlock, no keepalive, multipliers, ride-through, stops need a switch cycle");
    return 0;
}
