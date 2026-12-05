#include "pyro.h"
static bool power(const PyroInput *i) { return i->supply_present && !i->hardware_fault && i->now_ms-i->sample_ms<=150u; }
bool pyro_configure(PyroController *p,unsigned c,PyroMode mode,int32_t altitude,Phase phase) {
    if (c>=5 || mode>PYRO_MANUAL || altitude<0 || altitude>2200000 || phase!=CALIBRATION || p->armed) return false;
    p->channel[c]=(PyroChannel){.mode=mode,.altitude_mm=altitude}; return true;
}
bool pyro_arm(PyroController *p,const PyroInput *i) {
    if (i->phase!=CALIBRATION || !power(i) || i->hardware_busy) return false;
    bool any=false;
    for (unsigned c=0;c<5;c++) if (p->channel[c].mode!=PYRO_DISABLED) {
        any=true; if (i->continuity[c]!=CONT_CLOSED) return false;
    }
    p->armed=any; return any;
}
void pyro_disarm(PyroController *p) {
    p->armed=false;
    for (unsigned c=0;c<5;c++) if (p->channel[c].stage==PYRO_PENDING || p->channel[c].stage==PYRO_PULSING || p->channel[c].stage==PYRO_WAITING)
        p->channel[c].stage=PYRO_CANCELED;
}
bool pyro_manual(PyroController *p,unsigned c,const PyroInput *i) {
    if (c>=5 || i->phase!=CALIBRATION || !p->armed || !power(i) || i->continuity[c]!=CONT_CLOSED ||
        p->channel[c].mode==PYRO_DISABLED || p->channel[c].stage!=PYRO_IDLE) return false;
    p->channel[c].manual=p->channel[c].triggered=true; p->channel[c].stage=PYRO_PENDING; return true;
}
PyroAction pyro_step(PyroController *p,const PyroInput *i) {
    PyroAction a={0};
    if (!p->armed || !power(i) || i->phase==LANDED || i->phase==RECOVERED) {
        a.stop=i->hardware_busy; pyro_disarm(p); return a;
    }
    for (unsigned n=0;n<5;n++) {
        PyroChannel *c=&p->channel[n];
        if (c->mode==PYRO_DISABLED) continue;
        if (i->altitude_valid && i->altitude_mm>c->altitude_mm) c->above=true;
        bool descent=i->phase==APOGEE || i->phase==DESCENT;
        if (!c->triggered && descent && i->apogee_seen &&
            (c->mode==PYRO_APOGEE || (c->mode==PYRO_ALTITUDE && c->above && i->altitude_valid && i->altitude_mm<=c->altitude_mm))) {
            c->triggered=true; c->stage=PYRO_PENDING;
        }
        if (c->manual && i->phase!=CALIBRATION && (c->stage==PYRO_PENDING || c->stage==PYRO_PULSING || c->stage==PYRO_WAITING)) {
            if (c->stage==PYRO_PULSING) { a.stop=true; pyro_disarm(p); return a; }
            c->stage=PYRO_CANCELED; continue;
        }
        if (c->stage==PYRO_PULSING) {
            /* The DMA timer owns the falling edge. Drain voltage is unobservable
             * while the low-side MOSFET is on, so recheck only after turn-off. */
            if (i->hardware_busy) {
                if (i->now_ms-c->started_ms>220u) { a.stop=true; pyro_disarm(p); return a; }
                continue;
            }
            if (i->now_ms-c->started_ms<199u) { a.stop=true; pyro_disarm(p); return a; }
            c->finished_ms=i->now_ms;
            c->stage=c->attempts>=3 ? PYRO_DONE : PYRO_WAITING;
        }
        bool due=c->stage==PYRO_PENDING || (c->stage==PYRO_WAITING &&
                     i->now_ms-c->finished_ms>=(c->attempts==1 ? 500u : 1000u));
        if (c->stage==PYRO_WAITING && (int32_t)(i->sample_ms-c->finished_ms)>=20 && i->continuity[n]==CONT_OPEN)
            c->stage=PYRO_NO_CONTINUITY;
        if (!due || c->stage==PYRO_NO_CONTINUITY || i->hardware_busy) continue;
        bool fresh_after=c->attempts==0 || (int32_t)(i->sample_ms-c->finished_ms)>=20;
        if (!fresh_after || i->continuity[n]!=CONT_CLOSED) { c->stage=PYRO_NO_CONTINUITY; continue; }
        c->stage=PYRO_PULSING; c->started_ms=i->now_ms; c->attempts++;
        a.start_mask|=(uint8_t)(1u<<n);
    }
    if (a.stop) a.start_mask=0;
    return a;
}
