#include "phase.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"phase line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static void put(uint8_t *p,int32_t v) { for (unsigned b=0;b<4;b++) p[b]=(uint8_t)((uint32_t)v>>(8*b)); }
static Record fix={.kind=GNSS};
static void sample(Observer *o,unsigned t,int pa) {
    fix.uptime_ms=t; put(fix.pvt,t); o->motion.time_ms=t;
    observer_sample(o,t,pa,NULL,&fix);
}
static void launch_threshold(void) {
    LaunchWindow w={0}; FlightMotion m={.valid=true,.axial_force=30};
    for (unsigned n=0;n<20;n++) { m.time_ms=100+n; launch_sample(&w,&m,true); CHECK(!m.launch_seen); }
    m.time_ms=120; m.axial_force=0; launch_sample(&w,&m,true); CHECK(!m.launch_seen);
    m.axial_force=30;
    for (unsigned n=0;n<=21;n++) { m.time_ms=121+n*3125u/3000u; launch_sample(&w,&m,true); }
    CHECK(m.launch_seen);
    m.time_ms+=1501; m.valid=false; launch_sample(&w,&m,true); CHECK(!m.launch_seen);
    w=(LaunchWindow){0}; m.valid=true;
    for (unsigned n=0;n<50;n++) { m.time_ms+=4; launch_sample(&w,&m,true); CHECK(!m.launch_seen); }
}
static void gates(void) {
    Observer o; observer_init(&o); fix.pvt[20]=3; fix.pvt[21]=1;
    put(fix.pvt+40,500); put(fix.pvt+44,500); put(fix.pvt+68,100);
    sample(&o,20,101325); sample(&o,40,101325); sample(&o,60,101325); CHECK(observer_pad(&o));
    o.motion=(FlightMotion){.valid=true,.nose_down=-1,.velocity={0,0,-20},.acceleration={0,0,-20},.axial_force=30};
    sample(&o,80,101325); put(fix.pvt+36,10000); put(fix.pvt+56,-20000);
    for (unsigned t=100;t<=400;t+=20) sample(&o,t,100800);
    CHECK(o.phase==ON_PAD); /* Pressure + GNSS alone cannot launch. */
    o.motion.launch_seen=true; o.motion.nose_down=0;
    for (unsigned t=420;t<=700;t+=20) sample(&o,t,100800);
    CHECK(o.phase==ON_PAD); /* Correct body direction also required. */
    o.motion.nose_down=-1;
    for (unsigned t=720;t<=800;t+=20) sample(&o,t,100800);
    CHECK(o.phase==BOOST);
    o.motion.axial_force=0; o.motion.acceleration[2]=9;
    for (unsigned t=820;t<=1400;t+=20) sample(&o,t,100800);
    CHECK(o.phase==BOOST); /* Need decreasing estimated ascent speed. */
    o.motion.velocity[2]=-10;
    for (unsigned t=1420;t<=2000;t+=20) sample(&o,t,100800);
    CHECK(o.phase==COAST);

}

static int pressure_at(float agl) { return (int)lround(101325.0*pow(1.0-agl/44330.0,1.0/0.19029496)); }
static void prepare_coast(Observer *o,float horizontal) {
    observer_init(o); *o=(Observer){.phase=COAST,.reference_pa=101325,.peak_m=100,
        .have_pad_gnss=true,.pad_gnss_m=1000,.pad_gnss_accuracy=0.5f};
    o->motion=(FlightMotion){.valid=true,.nose_down=-1,.velocity={horizontal,0,-5},.acceleration={0,0,9}};
    fix=(Record){.kind=GNSS}; fix.pvt[20]=3; fix.pvt[21]=1;
    put(fix.pvt+40,500); put(fix.pvt+44,500); put(fix.pvt+68,100);
    put(fix.pvt+48,(int32_t)(horizontal*1000));
    put(fix.pvt+36,1100000); put(fix.pvt+56,-5000);
    sample(o,1000,pressure_at(100));
}
static void flight_sample(Observer *o,unsigned t,float h,float vd,int pa,bool new_epoch) {
    fix.uptime_ms=t; if (new_epoch) put(fix.pvt,t);
    put(fix.pvt+36,(int32_t)lroundf((1000+h)*1000)); put(fix.pvt+56,(int32_t)(vd*1000));
    o->motion.time_ms=t; o->motion.velocity[2]=vd;
    observer_sample(o,t,pa,NULL,&fix);
}
static void horizontal_and_attitude(void) {
    const float speeds[]={0,50,300,350,450};
    for (unsigned n=0;n<sizeof speeds/sizeof *speeds;n++) {
        Observer o; prepare_coast(&o,speeds[n]);
        /* Nose-up descent and substantial roll do not veto physical apogee. */
        o.motion.rate_norm=30;
        for (unsigned t=1020;t<=3200;t+=20) {
            float h=100-5*(float)(t-1000)*0.001f;
            flight_sample(&o,t,h,5,pressure_at(h),t%100==0);
        }
        CHECK(o.phase==DESCENT); CHECK(!o.tilt_over);
        if (speeds[n]>=220) { CHECK(!o.pressure_trusted); CHECK(o.pressure_peak_incomplete); }
    }
    Observer o; prepare_coast(&o,350);
    o.motion.nose_down=0.5f; o.motion.rate_norm=1;
    for (unsigned t=1020;t<=4000;t+=20) {
        float h=100+5*(float)(t-1000)*0.001f;
        flight_sample(&o,t,h,-5,pressure_at(0),t%100==0);
    }
    CHECK(o.tilt_over); CHECK(o.phase==COAST); /* Tilt plus pressure shock is not apogee. */
}
static void navigation_faults(void) {
    Observer o; prepare_coast(&o,350);
    for (unsigned t=1020;t<=3000;t+=20) flight_sample(&o,t,90,5,0,false);
    CHECK(o.phase==COAST); CHECK(o.descent_epochs==0); /* Arrival timestamps cannot refresh iTOW. */
    prepare_coast(&o,350); put(fix.pvt+44,20000);
    for (unsigned t=1020;t<=3000;t+=20) flight_sample(&o,t,90,5,0,t%100==0);
    CHECK(o.phase==COAST);
    prepare_coast(&o,350); put(fix.pvt+68,2000);
    for (unsigned t=1020;t<=3000;t+=20) flight_sample(&o,t,90,5,0,t%100==0);
    CHECK(o.phase==COAST);
    prepare_coast(&o,350);
    for (unsigned t=1020;t<=3000;t+=20) {
        put(fix.pvt,1000u-t/20u); flight_sample(&o,t,90,5,0,false);
    }
    CHECK(o.phase==COAST); /* Reordered epochs cannot create votes. */
    prepare_coast(&o,350);
    o.nav_tow=604799900u; put(fix.pvt,o.nav_tow);
    for (unsigned t=1020;t<=3200;t+=20) {
        if (t%100==0) put(fix.pvt,(604799900u+t-1000u)%604800000u);
        flight_sample(&o,t,100-5*(float)(t-1000)*0.001f,5,0,false);
    }
    CHECK(o.phase==DESCENT); /* Week rollover is an ordered epoch. */
    prepare_coast(&o,350);
    for (unsigned t=1020;t<=3000;t+=20) flight_sample(&o,t,110,5,0,t%100==0);
    CHECK(o.phase==COAST); /* Down velocity alone, without altitude fall, is insufficient. */
    prepare_coast(&o,350);
    float previous_peak=o.gnss_peak_lower_m;
    flight_sample(&o,1100,500,5,0,true);
    CHECK(o.gnss_peak_lower_m==previous_peak); /* One high, nominally accurate fix is not a peak. */
    for (unsigned t=1120;t<=4000;t+=20)
        flight_sample(&o,t,90+(float)(t-1120)*0.001f,5,0,t%100==0);
    CHECK(o.phase==COAST); /* Rising positions below a historic peak contradict descent. */
    prepare_coast(&o,350);
    for (unsigned t=1020;t<=4000;t+=20) flight_sample(&o,t,90,5,0,t%100==0);
    CHECK(o.phase==COAST); /* Three new epochs at one old height are not a falling trajectory. */
    prepare_coast(&o,350); put(fix.pvt+68,0);
    for (unsigned t=1020;t<=3200;t+=20)
        flight_sample(&o,t,100-5*(float)(t-1000)*0.001f,5,0,t%100==0);
    CHECK(o.phase==COAST);
    prepare_coast(&o,350);
    for (unsigned t=1020;t<=3200;t+=20) {
        put(fix.pvt,604800000u+t);
        flight_sample(&o,t,100-5*(float)(t-1000)*0.001f,5,0,false);
    }
    CHECK(o.phase==COAST);
}
static void pressure_quarantine(void) {
    Observer o; prepare_coast(&o,100);
    for (unsigned t=1020;t<=1600;t+=20) flight_sample(&o,t,100,-5,pressure_at(100),t%100==0);
    CHECK(o.filtered_valid && o.pressure_trusted);
    flight_sample(&o,1620,100,-5,pressure_at(300),true);
    CHECK(!o.filtered_valid && !o.pressure_trusted && o.pressure_peak_incomplete);
    CHECK(o.peak_m<101); /* Pressure spike never updates peak. */
    for (unsigned t=1640;t<=4000;t+=20) flight_sample(&o,t,100,-5,pressure_at(300),t%100==0);
    CHECK(!o.pressure_trusted && !o.filtered_valid); /* Stable offset cannot reacquire. */
    for (unsigned t=4020;t<=5600;t+=20) flight_sample(&o,t,100,-5,pressure_at(100),t%100==0);
    CHECK(o.pressure_trusted && o.filtered_valid);
    CHECK(o.phase==COAST);
    /* A missing pressure sensor still permits qualified high-horizontal descent. */
    prepare_coast(&o,350);
    for (unsigned t=1020;t<=3200;t+=20) flight_sample(&o,t,100-5*(float)(t-1000)*0.001f,5,0,t%100==0);
    CHECK(o.phase==DESCENT); CHECK(!o.filtered_valid);
    /* Fresh GNSS speed independently vetoes low-biased inertial speed. */
    prepare_coast(&o,0); put(fix.pvt+48,350000);
    for (unsigned t=1020;t<=1500;t+=20) flight_sample(&o,t,100,-5,pressure_at(100),t%100==0);
    CHECK(!o.pressure_trusted && o.pressure_peak_incomplete);
}
static void ballistic_latency(void) {
    const unsigned accuracies[]={500,2000,8000};
    for (unsigned a=0;a<3;a++) {
        Observer o; prepare_coast(&o,450);
        o.nav_seen=false; o.motion.velocity[2]=0;
        put(fix.pvt+44,(int32_t)accuracies[a]);
        o.have_sample=false; o.nav_seen=false;
        flight_sample(&o,1000,1000,0,0,true);
        unsigned confirmed=0;
        for (unsigned t=1020;t<=7000;t+=20) {
            float seconds=(float)(t-1000)*0.001f;
            float h=1000-0.5f*9.80665f*seconds*seconds;
            flight_sample(&o,t,h,9.80665f*seconds,0,t%100==0);
            if (o.phase==DESCENT) { confirmed=t-1000; break; }
        }
        CHECK(confirmed && confirmed<=6000u);
        printf("Pressure-excluded ballistic apogee vAcc %.1fm: %.2fs confirmation delay\n",
               (double)accuracies[a]*0.001,(double)confirmed*0.001);
    }
    Observer o; prepare_coast(&o,450);
    for (unsigned t=1020;t<=7000;t+=20) flight_sample(&o,t,100,0,0,t%100==0);
    CHECK(o.phase==COAST); /* Exact zero vertical velocity is not confirmed descent. */
}
static void descent_window_reset(void) {
    Observer o; prepare_coast(&o,450);
    for (unsigned t=1020;t<=1400;t+=20)
        flight_sample(&o,t,100+(float)(t-1000)*0.001f,5,0,t%100==0);
    CHECK(o.phase==COAST && o.descent_epochs>=3); /* False down-velocity while height rises. */
    for (unsigned t=1420;t<=1600;t+=20)
        flight_sample(&o,t,100.4f,-5,0,t%100==0);
    CHECK(o.phase==COAST && o.descent_epochs==0);
    /* A new velocity episode must establish its own falling-position window. */
    for (unsigned t=1620;t<=3000;t+=20)
        flight_sample(&o,t,99.0f,5,0,t%100==0);
    CHECK(o.phase==COAST);
    for (unsigned t=3020;t<=4600;t+=20)
        flight_sample(&o,t,99.0f-5*(float)(t-3000)*0.001f,5,0,t%100==0);
    CHECK(o.phase==DESCENT);
}
int main(void) {
    launch_threshold(); gates(); horizontal_and_attitude(); navigation_faults(); pressure_quarantine(); ballistic_latency();
    descent_window_reset();
    puts("Vertical-only apogee, quaternion tilt diagnostics, GNSS epoch confidence and pressure quarantine passed");
}
