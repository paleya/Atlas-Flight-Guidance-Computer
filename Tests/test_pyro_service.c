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
uint32_t HAL_GetTick(void) { return tick; }
uint64_t uptime_ms(void) { return tick; }
Phase current_phase(void) { return CALIBRATION; }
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
bool read_latest(Kind kind,Record *r) { (void)kind; (void)r; return false; }
bool pyro_hw_init(void) { return true; }
bool pyro_hw_busy(void) { return busy; }
bool pyro_hw_fault(void) { return false; }
bool pyro_hw_start(uint8_t mask) { CHECK(mask==1); starts++; busy=true; return true; }
void pyro_hw_stop(void) { CHECK(!locks); stops++; busy=false; }
int main(void) {
    Continuity sense={.supply_present=true,.state={CONT_CLOSED,CONT_CLOSED,CONT_CLOSED,CONT_CLOSED,CONT_CLOSED}};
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
    puts("Deployment/HIL exclusion, disarm persistence and preempted-start race checks passed");
}
