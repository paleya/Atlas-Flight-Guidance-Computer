#include "onboard.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"onboard line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static unsigned critical;
void taskENTER_CRITICAL(void) { critical++; }
void taskEXIT_CRITICAL(void) { CHECK(critical); critical--; }
static void put(uint8_t *p,uint32_t value) { for (unsigned i=0;i<4;i++) p[i]=(uint8_t)(value>>(8*i)); }
static void references(uint32_t us) {
    Record pressure={.kind=PRESSURE,.value={[2]=101325,[3]=1500,[6]=1,[9]=1}};
    Record mag={.kind=MAGNETIC,.value={131072,127304,124355}};
    estimator_pressure(&pressure,us); estimator_magnetic(&mag,us);
}
static void align_phase(Phase phase) {
    Record imu={.kind=IMU,.value={0,1,2,3,0,0,2049}};
    for (unsigned i=1;i<=2000;i++) {
        uint32_t us=(i*3125u)/3u;
        if (i%10==1) references(us);
        estimator_step(&imu,us,phase);
        estimator_background();
    }
    EstimatorStatus s; EskfState x;
    CHECK(estimator_snapshot(&x,&s)); CHECK(s.aligned && s.samples==2000 && !critical);
    CHECK(fabsf(x.bg[0]-0.0012217305f)<1e-8f && x.bg[1]<0 && x.bg[2]<0);
}
static void align(void) { align_phase(ON_PAD); }
static void pressure_quality_mailbox(void) {
    Record imu={.kind=IMU,.value={0,1,2,3,0,0,2049}};
    uint32_t us=2001u*3125u/3u;
    EskfState baseline, blocked, accepted; EstimatorStatus s;
    estimator_init(); align(); estimator_step(&imu,us,ON_PAD);
    CHECK(estimator_snapshot(&baseline,&s));
    Record pressure={.kind=PRESSURE,.value={[2]=101300,[3]=1500,[6]=1,[9]=0}};
    estimator_init(); align(); estimator_pressure(&pressure,us); estimator_step(&imu,us,ON_PAD);
    CHECK(estimator_snapshot(&blocked,&s) && s.rejected[0]==1 && s.accepted[0]==0);
    CHECK(memcmp(&baseline,&blocked,sizeof baseline)==0);
    /* A rejected raw sample cannot inherit a prior observer's trust bit. */
    pressure.value[6]=0; pressure.value[9]=1;
    estimator_init(); align(); estimator_pressure(&pressure,us); estimator_step(&imu,us,ON_PAD);
    CHECK(estimator_snapshot(&blocked,&s) && s.rejected[0]==1 && s.accepted[0]==0);
    CHECK(memcmp(&baseline,&blocked,sizeof baseline)==0);
    pressure.value[6]=1;
    pressure.value[9]=1;
    estimator_init(); align(); estimator_pressure(&pressure,us); estimator_step(&imu,us,ON_PAD);
    CHECK(estimator_snapshot(&accepted,&s) && s.accepted[0]==1);
    CHECK(accepted.p[2]<baseline.p[2]-0.01f);
}
static void alignment_cadence(void) {
    Record imu={.kind=IMU,.value={0,1,2,3,0,0,2049}};
    EstimatorStatus s; EskfState x;
    estimator_init();
    for (unsigned i=0;i<2100;i++) { references(1000u); estimator_step(&imu,1000u,ON_PAD); }
    CHECK(!estimator_snapshot(&x,&s) && !s.aligned);
    estimator_init();
    for (unsigned i=1;i<=2100;i++) { references(i*2000u); estimator_step(&imu,i*2000u,ON_PAD); }
    CHECK(!estimator_snapshot(&x,&s) && !s.aligned);
    estimator_init();
    for (unsigned i=1;i<=2100;i++) {
        uint32_t us=i*1042u;
        references(us);
        Record invalid={.kind=PRESSURE,.value={[2]=101325,[3]=1500,[6]=0,[9]=1}};
        estimator_pressure(&invalid,us); estimator_step(&imu,us,ON_PAD);
    }
    CHECK(!estimator_snapshot(&x,&s) && !s.aligned); /* Plausible digits cannot override acquisition failure. */
    estimator_init(); align();
    estimator_step(&imu,2000u*3125u/3u,ON_PAD); /* Repeated epoch faults after alignment. */
    CHECK(!estimator_snapshot(&x,&s));
    estimator_init(); align();
    estimator_step(&imu,2000u*3125u/3u+2000u,ON_PAD);
    CHECK(!estimator_snapshot(&x,&s)); /* Caller omission of gap reporting is contained. */
    for (unsigned axis=1;axis<=3;axis++) for (unsigned sign=0;sign<2;sign++) {
        estimator_init(); align();
        Record clipped=imu; clipped.value[axis]=sign ? INT16_MAX : INT16_MIN;
        estimator_step(&clipped,2001u*3125u/3u,COAST);
        CHECK(!estimator_snapshot(&x,&s)); /* Gyro clipping cannot be replaced by high-g acceleration. */
        EstimatorControlSample control;
        CHECK(!estimator_control_sample(&control) && control.faulted);
    }
}
int main(void) {
    alignment_cadence();
    pressure_quality_mailbox();
    estimator_init(); align();
    /* ADXL is read after the current IMU interrupt; it must still be usable. */
    uint32_t us=2001u*3125u/3u;
    Record high={.kind=HIGH_G,.value={-408,0,20}};
    Record imu={.kind=IMU,.value={0,1,2,3,31500,0,2049}};
    estimator_high_g(&high,us+50); estimator_step(&imu,us,ASCENT);
    EskfState x; EstimatorStatus s;
    CHECK(estimator_snapshot(&x,&s)); CHECK(x.v[0]>0.19f && !critical);
    estimator_gap(1); CHECK(!estimator_snapshot(&x,&s) && s.missed_samples==1);
    estimator_init(); align();
    /* A missing/stale high-g reading must not substitute clipped LSM data. */
    estimator_step(&imu,us,ASCENT); CHECK(!estimator_snapshot(&x,&s));
    estimator_init(); align();
    uint8_t pvt[92]={0}; pvt[11]=7; pvt[20]=3; pvt[21]=1;
    put(pvt+28,450000000); put(pvt+24,(uint32_t)-1200000000); put(pvt+32,100000);
    put(pvt+40,1000); put(pvt+44,2000); put(pvt+68,100);
    imu=(Record){.kind=IMU,.value={0,1,2,3,0,0,2049}};
    /* Establish geographic origin while on pad, then associate a full-second
     * packet with PPS and fuse its delayed epoch through the actual mailbox. */
    for (unsigned i=2001;i<=2950;i++) {
        us=i*3125u/3u;
        if (i%10==1) references(us);
        if (i==2010) { put(pvt,2100); estimator_pvt(pvt,us,2000000,true); }
        if (i==2909) { put(pvt,3000); estimator_pvt(pvt,us,3000000,true); }
        estimator_step(&imu,us,ON_PAD);
        if (i%3==0) estimator_background();
    }
    CHECK(estimator_snapshot(&x,&s));
    EstimatorControlSample control;
    CHECK(estimator_control_sample(&control) && control.time_us==us && control.have_pad_msl);
    CHECK(s.origin_set && s.accepted[0]>0 && s.accepted[1]>0 && s.accepted[2]==1 && !s.replaying);
    estimator_init();
    for (unsigned i=1;i<=2000;i++) { references(i*1000u); estimator_step(&imu,i*1000u,ASCENT); }
    CHECK(!estimator_snapshot(&x,&s) && !s.aligned);
    estimator_bench_mode(true); align_phase(CALIBRATION);
    CHECK(estimator_control_sample(&control) && !control.have_pad_msl);
    CHECK(estimator_snapshot(&x,&s) && !s.origin_set);
    estimator_bench_mode(false);
    CHECK(!estimator_snapshot(&x,&s));
    for (unsigned i=1;i<=2000;i++) { references(i*1042u); estimator_step(&imu,i*1042u,CALIBRATION); }
    CHECK(!estimator_snapshot(&x,&s) && !s.aligned); /* No residual bench alignment permission. */
    CHECK(!critical);
    puts("Onboard alignment, mailbox fusion, high-g freshness and fault reporting passed");
    return 0;
}
