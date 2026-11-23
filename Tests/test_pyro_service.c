#include "runtime.h"
#include "pyro_service.h"
#include "pyro_hw.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"pyro service line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint32_t tick=100;
static int locks;
static bool busy,inject_disarm;
static unsigned starts,stops,reports;
static Phase phase=CALIBRATION;
static bool have_pressure,have_apogee;
static Record pressure;
static const Continuity sense={.supply_present=true,.state={CONT_CLOSED,CONT_CLOSED,CONT_CLOSED,CONT_CLOSED,CONT_CLOSED}};
uint32_t HAL_GetTick(void) { return tick; }
uint64_t uptime_ms(void) { return tick; }
Phase current_phase(void) { return phase; }
void taskENTER_CRITICAL(void) { locks++; }
void taskEXIT_CRITICAL(void) {
    CHECK(locks>0); locks--;
    if (!locks && inject_disarm) {
        inject_disarm=false;
        CHECK(!strcmp(pyro_command(PYRO_CMD_DISARM,0,0,0),"OK"));
        CHECK(pyro_hil_inhibit(true));
    }
}
void service_alive(Service id) { (void)id; }
void osDelay(uint32_t ms) { (void)ms; }
void publish(Record *r) { (void)r; reports++; }
bool read_latest(Kind kind,Record *r) {
    if (kind==PRESSURE && have_pressure) { *r=pressure; return true; }
    if (kind==APOGEE_REPORT && have_apogee) { *r=(Record){.kind=APOGEE_REPORT}; return true; }
    return false;
}
bool pyro_hw_init(void) { return true; }
bool pyro_hw_busy(void) { return busy; }
bool pyro_hw_fault(void) { return false; }
bool pyro_hw_start(uint8_t mask) { CHECK(mask==1); starts++; busy=true; return true; }
void pyro_hw_stop(void) { CHECK(!locks); stops++; busy=false; }
static void poll(void) { pyro_sense(tick,&sense); pyro_service_poll(); }
static void altitude_setup(void) {
    phase=CALIBRATION; have_pressure=have_apogee=false; tick+=1000;
    CHECK(!strcmp(pyro_command(PYRO_CMD_DISARM,0,0,0),"OK"));
    CHECK(pyro_hil_inhibit(false)); poll();
    CHECK(!busy);
    poll(); /* Refresh the service snapshot after a previous hardware stop. */
    CHECK(!strcmp(pyro_command(PYRO_CMD_CONFIG,0,PYRO_ALTITUDE,100000),"OK"));
    CHECK(!strcmp(pyro_command(PYRO_CMD_ARM,0,0,0),"OK"));
    phase=DESCENT; have_apogee=have_pressure=true;
}
static void height(int32_t mm,int raw,int filtered,uint64_t stamp) {
    pressure=(Record){.kind=PRESSURE,.uptime_ms=stamp,.value={0,0,101325,0,0,mm,raw,mm,filtered}};
    poll();
}
static void altitude_quality(void) {
    /* Each rejected high sample must NOT establish the above-threshold latch. */
    for (unsigned mode=0;mode<6;mode++) {
        altitude_setup(); unsigned before=starts;
        int raw=mode!=1,filtered=mode!=0;
        uint64_t stamp=mode==2 ? tick-201u : mode==3 ? tick+1u : tick;
        if (mode==4) have_pressure=false;
        if (mode==5) { raw=0; filtered=0; }
        height(110000,raw,filtered,stamp);
        CHECK(starts==before && !busy);
        have_pressure=true; tick++;
        height(90000,1,1,tick);
        CHECK(starts==before && !busy);
        /* Real qualified evidence above, then the same rejected crossing,
         * must keep the pending channel idle until a qualified low sample. */
        tick++; height(110000,1,1,tick); CHECK(starts==before);
        tick++;
        stamp=mode==2 ? tick-201u : mode==3 ? tick+1u : tick;
        if (mode==4) have_pressure=false;
        height(90000,raw,filtered,stamp);
        CHECK(starts==before && !busy);
        have_pressure=true; tick++;
        height(90000,1,1,tick-200u); /* Inclusive 200 ms freshness boundary. */
        CHECK(starts==before+1 && busy);
    }
    CHECK(!strcmp(pyro_command(PYRO_CMD_DISARM,0,0,0),"OK")); poll();
    CHECK(!busy && !locks);
}
static void apogee_without_pressure(void) {
    phase=CALIBRATION; have_pressure=have_apogee=false; tick+=1000;
    poll();
    CHECK(!strcmp(pyro_command(PYRO_CMD_CONFIG,0,PYRO_APOGEE,0),"OK"));
    CHECK(!strcmp(pyro_command(PYRO_CMD_ARM,0,0,0),"OK"));
    phase=DESCENT; unsigned before=starts;
    poll(); CHECK(starts==before && !busy); /* Phase alone is insufficient. */
    have_apogee=true;
    poll(); CHECK(starts==before+1 && busy); /* Confirmed event is not baro-vetoed. */
    CHECK(!strcmp(pyro_command(PYRO_CMD_DISARM,0,0,0),"OK")); poll();
}
int main(void) {
    pyro_sense(tick,&sense); pyro_service_poll();
    CHECK(!strcmp(pyro_command(PYRO_CMD_CONFIG,0,PYRO_MANUAL,0),"OK"));
    CHECK(!strcmp(pyro_command(PYRO_CMD_ARM,0,0,0),"OK"));
    CHECK(!pyro_hil_inhibit(true)); /* Cannot steal an armed deployment session. */
    CHECK(!strcmp(pyro_command(PYRO_CMD_DISARM,0,0,0),"OK")); pyro_service_poll();
    CHECK(pyro_hil_inhibit(true));
    CHECK(!strcmp(pyro_command(PYRO_CMD_ARM,0,0,0),"HIL_ACTIVE"));
    CHECK(!strcmp(pyro_command(PYRO_CMD_FIRE,0,0,0),"HIL_ACTIVE"));
    CHECK(!strcmp(pyro_command(PYRO_CMD_CONFIG,1,PYRO_APOGEE,0),"HIL_ACTIVE"));
    pyro_service_poll(); CHECK(starts==0);
    unsigned before=stops,rows=reports;
    for (unsigned i=0;i<20;i++) { tick++; pyro_service_poll(); }
    CHECK(stops==before && reports==rows); /* Preserve continuity epochs and bounded logging while inhibited. */
    CHECK(pyro_hil_inhibit(false)); pyro_service_poll();
    CHECK(strcmp(pyro_command(PYRO_CMD_FIRE,0,0,0),"QUEUED")); /* No automatic rearming. */
    CHECK(!strcmp(pyro_command(PYRO_CMD_ARM,0,0,0),"OK"));
    CHECK(!strcmp(pyro_command(PYRO_CMD_FIRE,0,0,0),"QUEUED"));
    inject_disarm=true; pyro_service_poll(); CHECK(starts==0 && stops>0 && !locks);
    CHECK(!strcmp(pyro_command(PYRO_CMD_ARM,0,0,0),"HIL_ACTIVE"));
    altitude_quality();
    apogee_without_pressure();
    puts("Deployment/HIL exclusion, start-race and trusted filtered-altitude crossing checks passed");
}
