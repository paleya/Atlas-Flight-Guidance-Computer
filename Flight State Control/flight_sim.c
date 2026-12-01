#include "flight_sim.h"
#ifndef ATLAS_FLIGHT_SIM
#define ATLAS_FLIGHT_SIM 0
#endif
#if !ATLAS_FLIGHT_SIM
const char *flight_sim_request(void) { return "UNSUPPORTED"; }
bool flight_sim_active(void) { return false; }
void flight_sim_motion(FlightMotion *motion) { (void)motion; }
bool flight_sim_environment(uint64_t now_ms, int32_t *pressure_pa, Record *fix) {
    (void)now_ms; (void)pressure_pa; (void)fix; return false;
}
bool flight_sim_wants_pad(void) { return false; }
bool flight_sim_control(float *height_m, float *up_m_s) { (void)height_m; (void)up_m_s; return false; }
#else
#include "runtime.h"
#include "pyro_service.h"
#include "hil.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

/* Timeline. Request, 3 s still, On-Pad request (repeated until accepted), 5 s on the pad,
 * 2 s burn at 75 m/s^2 (about 150 m/s), coast with drag to about 900 m, 20 m/s descent,
 * touchdown, then rest until the phase machine declares Landed. */
enum { PAD_REQUEST_MS=3000, PAD_RETRY_MS=500, PAD_WAIT_MS=5000, BURN_MS=2000 };
static struct {
    bool active, apogee, landed;
    uint64_t start_ms, last_ms, pad_ms, pad_try_ms;
    double height, up, accel;
    int32_t base_pa;
} sim;

static void put(uint8_t *p, int32_t v) { for (unsigned b=0;b<4;b++) p[b]=(uint8_t)((uint32_t)v>>(8*b)); }
/* Caller holds the critical section. Steps of at most 5 ms up to now. */
static void advance(uint64_t now) {
    if (now>sim.last_ms+1000u) sim.last_ms=now-1000u; /* Never a long catch-up inside the lock. */
    while (sim.last_ms<now) {
        uint64_t step=now-sim.last_ms;
        if (step>5u) step=5u;
        sim.last_ms+=step;
        uint64_t flight=sim.pad_ms && sim.last_ms>sim.pad_ms+PAD_WAIT_MS ? sim.last_ms-sim.pad_ms-PAD_WAIT_MS : 0;
        if (!flight || sim.landed) { sim.accel=0.0; continue; }
        double dt=(double)step*1e-3;
        if (flight<=BURN_MS) sim.accel=75.0;
        else if (!sim.apogee) sim.accel=-9.80665-0.0006*sim.up*fabs(sim.up);
        else sim.accel=(-20.0-sim.up)/0.8;
        sim.up+=sim.accel*dt; sim.height+=sim.up*dt;
        if (flight>BURN_MS && !sim.apogee && sim.up<=0.0) sim.apogee=true;
        if (sim.apogee && sim.height<=0.0) { sim.height=0.0; sim.up=0.0; sim.accel=0.0; sim.landed=true; }
    }
}
const char *flight_sim_request(void) {
    if (current_phase()!=CALIBRATION || hil_enabled()) return "STATE";
    taskENTER_CRITICAL(); bool busy=sim.active; taskEXIT_CRITICAL();
    if (busy) return "STATE";
    if (!pyro_hil_inhibit(true)) return "DISARM_FIRST"; /* Held until the next power-on. */
    uint64_t now=uptime_ms();
    taskENTER_CRITICAL();
    memset(&sim,0,sizeof sim);
    sim.active=true; sim.start_ms=sim.last_ms=now;
    taskEXIT_CRITICAL();
    return "QUEUED";
}
bool flight_sim_active(void) {
    taskENTER_CRITICAL(); bool active=sim.active; taskEXIT_CRITICAL(); return active;
}
void flight_sim_motion(FlightMotion *m) {
    if (!m) return;
    taskENTER_CRITICAL();
    if (sim.active) {
        advance(m->time_ms);
        m->valid=true; m->rate_norm=0.0f; m->nose_down=-1.0f;
        m->velocity[0]=m->velocity[1]=0.0f; m->velocity[2]=(float)-sim.up;
        m->acceleration[0]=m->acceleration[1]=0.0f; m->acceleration[2]=(float)-sim.accel;
        /* Specific force along the nose: 1 g at rest, thrust plus 1 g in the burn, drag only after. */
        bool resting=!sim.pad_ms || sim.landed || sim.last_ms<=sim.pad_ms+PAD_WAIT_MS;
        m->axial_force=(float)(resting ? 9.80665 : sim.accel+9.80665);
    }
    taskEXIT_CRITICAL();
}
bool flight_sim_environment(uint64_t now, int32_t *pa, Record *fix) {
    if (!pa || !fix) return false;
    taskENTER_CRITICAL();
    bool active=sim.active;
    double height=0.0, up=0.0; int32_t base=0; uint64_t start=0;
    if (active) {
        advance(now);
        if (!sim.base_pa) sim.base_pa=*pa; /* The real pressure at the start is the pad pressure. */
        height=sim.height; up=sim.up; base=sim.base_pa; start=sim.start_ms;
    }
    taskEXIT_CRITICAL();
    if (!active) return false;
    *pa=(int32_t)lround((double)base*pow(1.0-height/44330.0,1.0/0.19029496));
    *fix=(Record){.kind=GNSS};
    fix->uptime_ms=now;
    put(fix->pvt,(int32_t)(1000u+((now-start)/100u)*100u));   /* A new epoch every 100 ms. */
    fix->pvt[20]=3; fix->pvt[21]=1;                             /* 3D fix, valid. */
    put(fix->pvt+36,(int32_t)lround(((double)FLIGHT_SIM_PAD_MSL_M+height)*1000.0));
    put(fix->pvt+40,500); put(fix->pvt+44,800);                 /* 0.5 m and 0.8 m accuracy. */
    put(fix->pvt+56,(int32_t)lround(-up*1000.0));
    put(fix->pvt+68,100);                                       /* 0.1 m/s speed accuracy. */
    return true;
}
bool flight_sim_wants_pad(void) {
    Phase phase=current_phase();
    uint64_t now=uptime_ms();
    bool ask=false;
    taskENTER_CRITICAL();
    if (sim.active && !sim.pad_ms) {
        if (phase==ON_PAD) sim.pad_ms=now;
        else if (phase==CALIBRATION && now-sim.start_ms>=PAD_REQUEST_MS && now-sim.pad_try_ms>=PAD_RETRY_MS) {
            sim.pad_try_ms=now; ask=true;
        }
    }
    taskEXIT_CRITICAL();
    return ask;
}
bool flight_sim_control(float *height_m, float *up_m_s) {
    taskENTER_CRITICAL();
    bool active=sim.active;
    if (active && height_m && up_m_s) { *height_m=(float)sim.height; *up_m_s=(float)sim.up; }
    taskEXIT_CRITICAL();
    return active;
}
#endif
