#include "continuity.h"
void continuity_update(Continuity *c,uint32_t now,int32_t supply,const int32_t drain[5],bool quiet) {
    /* Re-reading one ADC epoch is not another independent qualification vote.
     * A backwards timestamp also invalidates the existing qualification. */
    if (c->started && now==c->last_ms) {
        c->supply_present=false; c->supply_count=0;
        for (unsigned i=0;i<5;i++) { c->count[i]=0; c->state[i]=CONT_UNKNOWN; }
        return;
    }
    if (c->started && now-c->last_ms>150) { for (unsigned i=0;i<5;i++) c->count[i]=0; c->supply_count=0; }
    c->started=true; c->last_ms=now;
    bool power=supply>=10000 && supply<=18000;
    if (!power) c->supply_count=0; else if (c->supply_count<3) c->supply_count++;
    c->supply_present=c->supply_count>=3;
    for (unsigned i=0;i<5;i++) {
        unsigned candidate=CONT_UNKNOWN;
        if (quiet && power && drain[i]>=0 && drain[i]<=supply+supply/10) {
            if (drain[i]<=supply/5) candidate=CONT_OPEN;
            if (drain[i]>=supply*4/5) candidate=CONT_CLOSED;
        }
        if (candidate==CONT_UNKNOWN || candidate!=c->candidate[i]) c->count[i]=0;
        c->candidate[i]=(uint8_t)candidate;
        if (candidate && c->count[i]<3) c->count[i]++;
        c->state[i]=c->count[i]>=3 ? (uint8_t)candidate : CONT_UNKNOWN;
    }
}
