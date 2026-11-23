#include "pyro.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"pyro line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static PyroInput healthy(uint32_t now) {
    return (PyroInput){.now_ms=now,.sample_ms=now,.phase=CALIBRATION,.supply_present=true,
        .continuity={2,2,2,2,2},.altitude_valid=true};
}
static PyroAction step(PyroController *p,PyroInput *i,uint32_t now,bool busy,unsigned continuity) {
    i->now_ms=i->sample_ms=now; i->hardware_busy=busy;
    for (unsigned c=0;c<5;c++) i->continuity[c]=(uint8_t)continuity;
    return pyro_step(p,i);
}
static void sequence(uint32_t start) {
    PyroController p={0}; PyroInput i=healthy(start);
    CHECK(!pyro_arm(&p,&i));
    CHECK(pyro_configure(&p,0,PYRO_MANUAL,0,CALIBRATION));
    CHECK(pyro_arm(&p,&i)); CHECK(!pyro_configure(&p,0,PYRO_DISABLED,0,CALIBRATION));
    CHECK(pyro_manual(&p,0,&i)); CHECK(!pyro_manual(&p,0,&i));
    CHECK(step(&p,&i,start,false,2).start_mask==1);
    CHECK(!step(&p,&i,start+199,true,0).stop); /* Drain sensing is blanked during firing. */
    CHECK(!step(&p,&i,start+200,false,0).start_mask);
    CHECK(p.channel[0].stage==PYRO_WAITING);
    CHECK(!step(&p,&i,start+699,false,2).start_mask);
    CHECK(step(&p,&i,start+700,false,2).start_mask==1);
    CHECK(!step(&p,&i,start+899,true,0).stop);
    CHECK(!step(&p,&i,start+900,false,0).start_mask);
    CHECK(!step(&p,&i,start+1899,false,2).start_mask);
    CHECK(step(&p,&i,start+1900,false,2).start_mask==1);
    CHECK(!step(&p,&i,start+2100,false,0).start_mask);
    CHECK(p.channel[0].stage==PYRO_DONE && p.channel[0].attempts==3);
    CHECK(!step(&p,&i,start+9999,false,2).start_mask);
    CHECK(!pyro_manual(&p,0,&i));
}
static void faults(void) {
    for (unsigned condition=0;condition<6;condition++) {
        PyroController p={0}; PyroInput i=healthy(1000);
        CHECK(pyro_configure(&p,2,PYRO_APOGEE,0,CALIBRATION));
        CHECK(pyro_arm(&p,&i)); i.phase=DESCENT; i.apogee_seen=true;
        CHECK(step(&p,&i,1000,false,2).start_mask==4);
        step(&p,&i,1200,false,0);
        i.now_ms=i.sample_ms=1700; i.hardware_busy=false;
        i.continuity[2]=CONT_CLOSED;
        if (condition==0) i.continuity[2]=CONT_OPEN;
        if (condition==1) i.continuity[2]=CONT_UNKNOWN;
        if (condition==2) i.sample_ms=1100;
        if (condition==3) i.supply_present=false;
        if (condition==4) i.hardware_fault=true;
        if (condition==5) i.phase=LANDED;
        CHECK(!pyro_step(&p,&i).start_mask && p.channel[2].attempts==1);
        CHECK(!step(&p,&i,2000,false,2).start_mask); /* Loss latches: no later retry. */
    }
    PyroController p={0}; PyroInput i=healthy(10);
    pyro_configure(&p,0,PYRO_MANUAL,0,CALIBRATION); pyro_arm(&p,&i); pyro_manual(&p,0,&i);
    CHECK(pyro_step(&p,&i).start_mask==1);
    CHECK(step(&p,&i,231,true,0).stop && !p.armed); /* Stuck busy */
    p=(PyroController){0}; i=healthy(100);
    pyro_configure(&p,0,PYRO_MANUAL,0,CALIBRATION); pyro_arm(&p,&i); pyro_manual(&p,0,&i);
    pyro_step(&p,&i); i.phase=ON_PAD;
    CHECK(step(&p,&i,101,true,2).stop && !p.armed);
}
static void deployment(void) {
    PyroController p={0}; PyroInput i=healthy(100);
    CHECK(pyro_configure(&p,0,PYRO_APOGEE,0,CALIBRATION));
    CHECK(pyro_configure(&p,4,PYRO_ALTITUDE,300000,CALIBRATION));
    CHECK(!pyro_configure(&p,5,PYRO_APOGEE,0,CALIBRATION));
    CHECK(!pyro_configure(&p,3,PYRO_APOGEE,0,ON_PAD));
    i.continuity[4]=CONT_OPEN; CHECK(!pyro_arm(&p,&i));
    i.continuity[4]=CONT_CLOSED; CHECK(pyro_arm(&p,&i));
    i.phase=COAST; i.altitude_mm=1000000;
    CHECK(!pyro_step(&p,&i).start_mask);
    i.phase=DESCENT;
    CHECK(!step(&p,&i,200,false,2).start_mask); /* Missing confirmed apogee */
    i.apogee_seen=true;
    CHECK(step(&p,&i,201,false,2).start_mask==1);
    step(&p,&i,401,false,0);
    step(&p,&i,450,false,1); /* Apogee charge has opened. */
    i.altitude_mm=300000; i.altitude_valid=false;
    CHECK(!step(&p,&i,501,false,2).start_mask);
    i.altitude_valid=true;
    CHECK(step(&p,&i,502,false,2).start_mask==16);
    CHECK(p.channel[0].attempts==1 && p.channel[0].stage==PYRO_NO_CONTINUITY);
}
static void sensing(void) {
    Continuity c={0}; int32_t drain[5]={15000,0,7000,-1,20000};
    for (unsigned n=0;n<3;n++) continuity_update(&c,20*n,16000,drain,true);
    CHECK(c.supply_present && c.state[0]==CONT_CLOSED && c.state[1]==CONT_OPEN);
    CHECK(!c.state[2] && !c.state[3] && !c.state[4]);
    continuity_update(&c,60,16000,drain,false); CHECK(!c.state[0]);
    for (unsigned n=4;n<7;n++) continuity_update(&c,20*n,16000,drain,true);
    CHECK(c.state[0]==CONT_CLOSED);
    continuity_update(&c,300,16000,drain,true); CHECK(!c.state[0] && !c.supply_present);
    continuity_update(&c,320,0,drain,true); CHECK(!c.state[0]);
    c=(Continuity){0};
    for (unsigned n=0;n<10;n++) continuity_update(&c,400,16000,drain,true);
    CHECK(!c.supply_present && c.state[0]==CONT_UNKNOWN);
    for (unsigned n=1;n<=3;n++) continuity_update(&c,400+n*20u,16000,drain,true);
    CHECK(c.supply_present && c.state[0]==CONT_CLOSED);
    continuity_update(&c,450,16000,drain,true);
    CHECK(!c.supply_present && c.state[0]==CONT_UNKNOWN); /* Reordered conversion. */
}
int main(void) {
    sequence(1000); sequence(UINT32_MAX-1000u); faults(); deployment(); sensing();
    puts("Pyro continuity, phase interlocks, per-channel triggers and bounded retries passed");
}
