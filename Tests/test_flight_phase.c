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
    o.motion.velocity[0]=50; o.motion.velocity[2]=2; put(fix.pvt+36,0); put(fix.pvt+56,2000);
    o.motion.rate_norm=30;
    for (unsigned t=2020;t<=3000;t+=20) sample(&o,t,101250);
    CHECK(o.phase==COAST); /* Implausibly high gyro rate rejects the event. */
    o.motion.rate_norm=0; fix.pvt[21]=0;
    for (unsigned t=3020;t<=3300;t+=20) sample(&o,t,101250);
    CHECK(o.phase==COAST); /* No confirmed GNSS descent. */
    fix.pvt[21]=1;
    for (unsigned t=3320;t<=3600;t+=20) { put(fix.pvt+36,(int32_t)t*100); sample(&o,t,101250); }
    CHECK(o.phase==COAST); /* A still-rising GNSS altitude contradicts its down velocity. */
    put(fix.pvt+36,0);
    for (unsigned t=3620;t<=3900;t+=20) sample(&o,t,101250);
    CHECK(o.phase==DESCENT); /* Horizontal motion does not prevent apogee. */
}
int main(void) { launch_threshold(); gates(); puts("Multisensor flight gates, persistence, data gaps and horizontal apogee passed"); }
