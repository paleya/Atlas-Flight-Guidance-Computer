#include "runtime.h"
#include "roll_flight.h"
#include "servo_pwm.h"
#include "onboard.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"servo service line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint32_t tick;
static Phase phase=CALIBRATION;
static bool enabled;
static bool estimator_fault;
static int lock;
static uint16_t pwm[4];
uint32_t HAL_GetTick(void) { return tick; }
Phase current_phase(void) { return phase; }
void taskENTER_CRITICAL(void) { lock++; }
void taskEXIT_CRITICAL(void) { CHECK(lock>0); lock--; }
void servo_pwm_init(void) { enabled=true; }
void servo_pwm_neutral(void) { for (unsigned i=0;i<4;i++) pwm[i]=1520; }
void servo_pwm_write(const uint16_t p[4],uint32_t stamp) {
    (void)stamp; for (unsigned i=0;i<4;i++) { CHECK(p[i]>=1000 && p[i]<=2000); pwm[i]=p[i]; }
}
void servo_pwm_enable(bool on) { enabled=on; }
uint32_t servo_pwm_timeouts(void) { return 0; }
bool estimator_control_sample(EstimatorControlSample *s) { *s=(EstimatorControlSample){.faulted=estimator_fault}; return false; }
void publish(Record *r) { (void)r; }
void estimator_bench_mode(bool on) { (void)on; }
bool pyro_hil_inhibit(bool on) { (void)on; return true; }
static void advance(void) { tick++; flight_roll_step(tick*1000); }
int main(void) {
    flight_roll_init(); CHECK(!flight_servo_request(2,1000,500)); CHECK(!flight_servo_request(3,31000,500));
    CHECK(flight_servo_request(4,-30000,100));
    for (unsigned n=0;n<90;n++) advance();
    CHECK(enabled && pwm[1]==1220 && pwm[0]==1520 && pwm[2]==1520 && pwm[3]==1520);
    for (unsigned n=0;n<10;n++) advance();
    CHECK(pwm[1]==1520); /* Lease expiration returns to neutral. */
    CHECK(flight_servo_request(6,20000,1000)); advance(); CHECK(pwm[3]>1520);
    phase=ON_PAD; advance(); CHECK(pwm[3]==1520 && !flight_servo_request(6,20000,100));
    phase=BOOST; advance(); CHECK(pwm[3]==1520);
    phase=COAST; advance(); CHECK(pwm[3]==1520); /* Missing model/estimate still inhibits. */
    phase=LANDED; advance(); CHECK(!enabled);
    CHECK(flight_servo_request(3,10000,100)); advance(); CHECK(enabled);
    phase=RECOVERED; advance(); CHECK(!enabled && !lock);
    phase=CALIBRATION;
    CHECK(flight_servo_request(3,20000,1000));
    for (unsigned n=0;n<20;n++) advance();
    CHECK(pwm[0]>1520);
    flight_roll_fault(); flight_actuator_service(tick*1000u);
    for (unsigned i=0;i<4;i++) CHECK(pwm[i]==1520);
    advance(); CHECK(pwm[0]==1520); /* Sensor recovery cannot revive a canceled lease. */
    CHECK(flight_servo_request(3,20000,1000)); advance(); CHECK(pwm[0]>1520);
    estimator_fault=true; advance(); CHECK(pwm[0]==1520);
    estimator_fault=false; advance(); CHECK(pwm[0]==1520); /* Numerical fault also revokes the lease. */
    puts("Manual servo leases, channel routing, phase changes and landed PWM release passed");
}
