/* One complete synthetic flight through the real phase machine (Flight State Control/phase.c):
 * pad -> boost -> coast -> descent (apogee) -> landed, with the detection delay of each stage
 * measured against the simulated truth. Vertical flight, 50 Hz evidence, 10 Hz GNSS epochs,
 * ISA pressure. Same inputs as test_flight_phase.c: pressure, GNSS record, IMU record, motion. */
#include "phase.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"full flight line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static void put(uint8_t *p,int32_t v) { for (unsigned b=0;b<4;b++) p[b]=(uint8_t)((uint32_t)v>>(8*b)); }
static int pressure_at(double agl) { return (int)lround(101325.0*pow(1.0-agl/44330.0,1.0/0.19029496)); }
static const char *name(Phase p) {
    return p==CALIBRATION ? "calibration" : p==ON_PAD ? "on-pad" : p==BOOST ? "boost" : p==COAST ? "coast" :
           p==ASCENT ? "ascent" : p==APOGEE ? "apogee" : p==DESCENT ? "descent" : p==LANDED ? "landed" : "other";
}

int main(void) {
    enum { STEP_MS=20, IGNITION_MS=5000, BURN_MS=1600, PAD_MSL_M=1000 };
    Observer o; observer_init(&o);
    LaunchWindow window={0};
    Record fix={.kind=GNSS}, imu={.kind=IMU};
    fix.pvt[20]=3; fix.pvt[21]=1;                     /* 3D fix, valid. */
    put(fix.pvt+40,500); put(fix.pvt+44,800); put(fix.pvt+68,100); /* hAcc 0.5 m, vAcc 0.8 m, sAcc 0.1 m/s. */
    double h=0, v=0;                                   /* Height above the pad (m), upward speed (m/s). */
    unsigned burnout_ms=0, apogee_ms=0, touchdown_ms=0, boost_ms=0, coast_ms=0, descent_ms=0, landed_ms=0, pad_ms=0;
    double apogee_m=0, peak_speed=0;
    bool landed_truth=false;
    for (unsigned t=STEP_MS; t<=180000 && !landed_ms; t+=STEP_MS) {
        /* Truth: 7 g net for the burn, then gravity and drag, a parachute after apogee, then rest. */
        double a=0;
        const double dt=STEP_MS*1e-3;
        if (!landed_truth) {
            if (t>IGNITION_MS && t<=IGNITION_MS+BURN_MS) a=70.0;
            else if (t>IGNITION_MS+BURN_MS && !apogee_ms) a=-9.80665-0.0012*v*fabs(v);
            else if (apogee_ms) a=(-7.0-v)/0.8;        /* Settles to 7 m/s down. */
            v+=a*dt; h+=v*dt;
            if (t>IGNITION_MS && v>peak_speed) peak_speed=v;
            if (!burnout_ms && t>=IGNITION_MS+BURN_MS) burnout_ms=t;
            if (burnout_ms && !apogee_ms && v<=0) { apogee_ms=t; apogee_m=h; }
            if (apogee_ms && h<=0) { h=0; v=0; a=0; landed_truth=true; touchdown_ms=t; }
        }
        /* What the flight computer would have: estimator motion, GNSS, pressure, raw IMU. */
        bool thrusting=t>IGNITION_MS && t<=IGNITION_MS+BURN_MS;
        o.motion.valid=true; o.motion.time_ms=t;
        o.motion.velocity[0]=o.motion.velocity[1]=0; o.motion.velocity[2]=(float)-v;
        o.motion.acceleration[0]=o.motion.acceleration[1]=0; o.motion.acceleration[2]=(float)-a;
        o.motion.axial_force=(float)(landed_truth || t<=IGNITION_MS ? 9.80665 : a+9.80665); /* Specific force along the nose. */
        o.motion.nose_down=-1.0f; o.motion.rate_norm=0;
        for (unsigned k=0;k<STEP_MS;k++) {             /* The launch detector sees every ~1 ms sample. */
            FlightMotion m=o.motion; m.time_ms=t-STEP_MS+1+k; m.launch_seen=false;
            launch_sample(&window,&m,o.phase==ON_PAD);
            if (m.launch_seen) o.motion.launch_seen=true;
        }
        (void)thrusting;
        fix.uptime_ms=t;
        if (t%100==0) {                                /* New GNSS epoch every 100 ms. */
            put(fix.pvt,(int32_t)t);
            put(fix.pvt+36,(int32_t)lround((PAD_MSL_M+h)*1000.0)); put(fix.pvt+56,(int32_t)lround(-v*1000.0));
        }
        imu.uptime_ms=t;                               /* Raw LSM6 counts: still, 1 g along the nose. */
        imu.value[1]=imu.value[2]=imu.value[3]=0; imu.value[4]=0; imu.value[5]=-2049; imu.value[6]=0;
        if (!landed_truth) { imu.value[1]=900; imu.value[5]=(int32_t)(-2049.0*(a+9.80665)/9.80665); } /* In flight: not stationary. */
        Phase before=o.phase;
        observer_sample(&o,t,pressure_at(h),&imu,&fix);
        if (t==3000) { CHECK(observer_pad(&o)); pad_ms=t; }  /* The operator's "On-Pad" command, rocket still. */
        if (o.phase!=before) {
            printf("  t=%7.2f s  %-8s -> %-8s  (height %.0f m, speed %+.0f m/s)\n",t*1e-3,name(before),name(o.phase),h,v);
            if (o.phase==BOOST) boost_ms=t;
            if (o.phase==COAST) coast_ms=t;
            if (o.phase==DESCENT) descent_ms=t;
            if (o.phase==LANDED) landed_ms=t;
        }
        /* Order: no stage may be entered before the flight has really reached it. */
        if (t<=IGNITION_MS) CHECK(o.phase==CALIBRATION || o.phase==ON_PAD);
        if (!burnout_ms) CHECK(o.phase!=COAST && o.phase!=DESCENT && o.phase!=LANDED);
        if (!apogee_ms) CHECK(o.phase!=DESCENT && o.phase!=LANDED);
        if (!touchdown_ms) CHECK(o.phase!=LANDED);
    }
    CHECK(pad_ms && boost_ms && coast_ms && descent_ms && landed_ms);
    printf("truth: ignition %.2f s, burnout %.2f s (%.0f m/s), apogee %.2f s at %.0f m, touchdown %.2f s\n",
           IGNITION_MS*1e-3,burnout_ms*1e-3,peak_speed,apogee_ms*1e-3,apogee_m,touchdown_ms*1e-3);
    printf("detection delay: boost %.2f s after ignition, coast %.2f s after burnout, descent %.2f s after apogee, landed %.1f s after touchdown\n",
           (boost_ms-IGNITION_MS)*1e-3,(coast_ms-burnout_ms)*1e-3,(descent_ms-apogee_ms)*1e-3,(landed_ms-touchdown_ms)*1e-3);
    printf("recorded peak height %.0f m against a true apogee of %.0f m\n",o.peak_m,apogee_m);
    CHECK(boost_ms-IGNITION_MS<=600);                  /* Launch confirmed within 0.6 s. */
    CHECK(coast_ms>=burnout_ms && coast_ms-burnout_ms<=700);
    CHECK(descent_ms>=apogee_ms && descent_ms-apogee_ms<=4000);
    CHECK(landed_ms-touchdown_ms>=20000 && landed_ms-touchdown_ms<=24000);
    CHECK(fabs(o.peak_m-apogee_m)<5.0);
    puts("Full flight: every stage entered in order, none early, delays within bounds");
    return 0;
}
