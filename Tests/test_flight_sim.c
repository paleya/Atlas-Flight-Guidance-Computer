/* The on-board simulated flight (Flight State Control/flight_sim.c, ATLAS_FLIGHT_SIM=1) driving the
 * real phase machine exactly as Core/runtime.c wires it: motion evidence every IMU sample, pressure
 * and GNSS every pressure sample, the On-Pad request when the simulation asks for it. */
#include "flight_sim.h"
#include "runtime.h"
#include "hil.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"flight sim line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint64_t now_ms;
static Observer o;
static bool armed,inhibited,session;
uint64_t uptime_ms(void) { return now_ms; }
Phase current_phase(void) { return o.phase; }
void taskENTER_CRITICAL(void) {}
void taskEXIT_CRITICAL(void) {}
bool pyro_hil_inhibit(bool on) { if (on && armed) return false; inhibited=on; return true; }
bool hil_enabled(void) { return session; }
static const char *name(Phase p) {
    return p==CALIBRATION ? "calibration" : p==ON_PAD ? "on-pad" : p==BOOST ? "boost" : p==COAST ? "coast" :
           p==ASCENT ? "ascent" : p==APOGEE ? "apogee" : p==DESCENT ? "descent" : p==LANDED ? "landed" : "other";
}

int main(void) {
    observer_init(&o);
    LaunchWindow window={0};
    FlightMotion flight_motion={0};
    Record imu={.kind=IMU}, none={0};
    int32_t pressure=96677; float h,up;
    /* Inactive: the hooks change nothing. */
    FlightMotion probe={.time_ms=1,.axial_force=3.0f};
    flight_sim_motion(&probe); CHECK(probe.axial_force==3.0f && !flight_sim_active());
    CHECK(!flight_sim_environment(1,&pressure,&none) && pressure==96677 && !flight_sim_wants_pad() && !flight_sim_control(&h,&up));
    unsigned ignition=0,burnout=0,apogee=0,touchdown=0,pad=0,boost=0,coast=0,descent=0,landed=0;
    double peak=0,peak_up=0;
    for (now_ms=1; now_ms<=240000 && !landed; now_ms++) {
        if (now_ms==1000) { armed=true; CHECK(!strcmp(flight_sim_request(),"DISARM_FIRST") && !flight_sim_active()); armed=false; }
        if (now_ms==1500) { session=true; CHECK(!strcmp(flight_sim_request(),"STATE")); session=false; }
        if (now_ms==2000) { CHECK(!strcmp(flight_sim_request(),"QUEUED") && flight_sim_active() && inhibited); CHECK(!strcmp(flight_sim_request(),"STATE")); }
        /* Motion task, every sample. */
        FlightMotion m={.time_ms=now_ms,.valid=false,.axial_force=9.80665f};
        flight_sim_motion(&m);
        launch_sample(&window,&m,o.phase==ON_PAD);
        flight_motion=m;
        /* Truth, from the simulation itself. */
        if (flight_sim_control(&h,&up)) {
            if (!ignition && up>0.01f) ignition=(unsigned)now_ms;
            if (up>peak_up) peak_up=up;
            if (ignition && !burnout && m.acceleration[2]>0.0f) burnout=(unsigned)now_ms;
            if (burnout && !apogee && up<=0.0f) { apogee=(unsigned)now_ms; }
            if (h>peak) peak=h;
            if (apogee && !touchdown && h<=0.0f) touchdown=(unsigned)now_ms;
        }
        if (now_ms%20) continue;
        /* Environment task, every pressure sample (50 Hz): the real sensors read a still bench. */
        int32_t pa=96677; Record fix={0}; bool have_fix=false;
        imu.uptime_ms=now_ms; imu.value[5]=-2049;
        imu.value[1]=46; imu.value[2]=-3; /* The flight unit's real gyro at rest: 46 counts of offset on roll. */
        if (flight_sim_environment(now_ms,&pa,&fix)) have_fix=true;
        o.motion=flight_motion;
        Phase before=o.phase;
        observer_sample(&o,now_ms,pa,&imu,have_fix ? &fix : NULL);
        if (flight_sim_wants_pad()) observer_pad(&o);
        if (o.phase!=before || (before==CALIBRATION && o.phase==ON_PAD && !pad)) {
            printf("  t=%7.2f s  -> %-8s (height %.0f m, speed %+.0f m/s)\n",now_ms*1e-3,name(o.phase),(double)h,(double)up);
            if (o.phase==ON_PAD) pad=(unsigned)now_ms;
            if (o.phase==BOOST) boost=(unsigned)now_ms;
            if (o.phase==COAST) coast=(unsigned)now_ms;
            if (o.phase==DESCENT) descent=(unsigned)now_ms;
            if (o.phase==LANDED) landed=(unsigned)now_ms;
        }
        if (!ignition) CHECK(o.phase==CALIBRATION || o.phase==ON_PAD);
        if (!burnout) CHECK(o.phase!=COAST && o.phase!=DESCENT && o.phase!=LANDED);
        if (!apogee) CHECK(o.phase!=DESCENT && o.phase!=LANDED);
        if (!touchdown) CHECK(o.phase!=LANDED);
    }
    CHECK(pad && boost && coast && descent && landed && inhibited);
    printf("simulated flight: ignition %.2f s, burnout %.2f s (%.0f m/s), apogee %.2f s at %.0f m, touchdown %.2f s\n",
           ignition*1e-3,burnout*1e-3,peak_up,apogee*1e-3,peak,touchdown*1e-3);
    printf("phase machine: boost +%.2f s, coast +%.2f s, descent +%.2f s, landed +%.1f s; coast lasts %.1f s\n",
           (boost-ignition)*1e-3,(coast-burnout)*1e-3,(descent-apogee)*1e-3,(landed-touchdown)*1e-3,(descent-coast)*1e-3);
    CHECK(pad>=5000 && pad<=6000 && ignition>=pad+5000 && ignition<=pad+5100);
    CHECK(boost-ignition<=600 && coast>=burnout && coast-burnout<=700 && descent>=apogee && descent-apogee<=4000);
    CHECK(landed-touchdown>=20000 && landed-touchdown<=24000 && peak>600 && peak<1100 && peak_up>140 && peak_up<160);
    puts("On-board simulated flight: refused while armed or in a session, every stage in order, none early");
    return 0;
}
