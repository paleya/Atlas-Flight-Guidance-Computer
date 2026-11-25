#include "replay_async.h"
#include <string.h>

static void save(NavEstimate *out,const Eskf *f) {
    out->x=f->x; out->high_g=f->high_g; memcpy(out->p,f->p,sizeof out->p);
    out->baro_guard=f->baro_guard;
}
static void restore(Eskf *f,const NavEstimate *in) {
    f->x=in->x; f->high_g=in->high_g; memcpy(f->p,in->p,sizeof f->p);
    f->baro_guard=in->baro_guard;
}
static EskfResult cancel(const NavShared *s,NavReplayWorker *w,EskfResult result) {
    s->lock();
    if (w->generation==*s->generation) s->navigation->replay_active=false;
    w->active=false;
    s->unlock();
    return result;
}
EskfResult nav_async_begin(const NavShared *s,NavReplayWorker *w,uint32_t generation,uint32_t us,
                          const float p[3],const float v[3],const float variance[6]) {
    if (!s || !w || !s->navigation || !s->generation || !s->lock || !s->unlock || !p || !v || !variance)
        return ESKF_INVALID;
    Navigation *n=s->navigation;
    s->lock();
    if (generation!=*s->generation) { s->unlock(); return ESKF_STALE; }
    if (w->active && w->generation==*s->generation) { s->unlock(); return ESKF_BUSY; }
    w->active=false;
    if (!n->count) { s->unlock(); return ESKF_NOT_READY; }
    unsigned oldest=(n->head+NAV_HISTORY+1-n->count)%NAV_HISTORY;
    if ((n->have_gnss && (int32_t)(us-n->last_gnss_us)<=0) ||
        (int32_t)(us-n->history[oldest].time_us)<0 ||
        (int32_t)(n->history[n->head].time_us-us)<0) { s->unlock(); return ESKF_STALE; }
    unsigned best=oldest; uint32_t distance=UINT32_MAX;
    for (unsigned i=0;i<n->count;i++) {
        unsigned ix=(oldest+i)%NAV_HISTORY;
        int32_t d=(int32_t)(n->history[ix].time_us-us);
        uint32_t magnitude=(uint32_t)(d<0 ? -d : d);
        if (magnitude<distance) { best=ix; distance=magnitude; }
    }
    if (distance>1500u) { s->unlock(); return ESKF_STALE; }
    w->generation=*s->generation;
    /* Worker scratch is never reset or touched by the motion task. */
    w->filter.config=n->filter.config; w->filter.aligned=n->filter.aligned;
    w->filter.pressure_ref_pa=n->filter.pressure_ref_pa; w->filter.temperature_ref_k=n->filter.temperature_ref_k;
    w->filter.mag_ref_norm=n->filter.mag_ref_norm;
    memcpy(w->filter.mag_ref_n,n->filter.mag_ref_n,sizeof w->filter.mag_ref_n);
    restore(&w->filter,&n->history[best].estimate);
    w->start=w->cursor=best; w->start_tick=w->tick=n->history[best].tick;
    s->unlock();
    EskfResult r=eskf_gnss(&w->filter,p,v,variance);
    s->lock();
    if (w->generation!=*s->generation) { s->unlock(); return ESKF_STALE; }
    /* Live prediction may have retired the matched slot during the update. */
    if ((r==ESKF_OK || r==ESKF_REJECTED) && n->tick-w->start_tick<NAV_HISTORY) {
        n->have_gnss=true; n->last_gnss_us=us; n->last_gnss_tick=w->start_tick;
    }
    if (r==ESKF_OK) {
        save(&w->corrected[best],&w->filter); w->active=true; n->replay_active=true;
    }
    s->unlock();
    return r;
}
EskfResult nav_async_advance(const NavShared *s,NavReplayWorker *w,unsigned budget) {
    if (!s || !w || !s->navigation || !s->generation || !s->lock || !s->unlock) return ESKF_INVALID;
    if (!w->active) return ESKF_NOT_READY;
    Navigation *n=s->navigation;
    for (;;) {
        s->lock();
        if (w->generation!=*s->generation) { w->active=false; s->unlock(); return ESKF_STALE; }
        if (w->tick==n->tick) {
            /* No arithmetic under the commit lock. Update the retained history
             * and nominal/P as one transaction; profile this bounded SRAM copy. */
            unsigned first=n->tick-w->start_tick>=NAV_HISTORY ? (n->head+1)%NAV_HISTORY : w->start;
            for (unsigned i=first;;i=(i+1)%NAV_HISTORY) {
                n->history[i].estimate=w->corrected[i];
                if (i==n->head) break;
            }
            BaroGuard live_guard=n->filter.baro_guard;
            restore(&n->filter,&w->corrected[n->head]); n->filter.last_nis=w->filter.last_nis;
            baro_guard_preserve(&n->filter.baro_guard,&live_guard);
            n->history[n->head].estimate.baro_guard=n->filter.baro_guard;
            n->replay_active=w->active=false;
            s->unlock(); return ESKF_OK;
        }
        if (!budget--) { s->unlock(); return ESKF_BUSY; }
        unsigned next=(w->cursor+1)%NAV_HISTORY;
        if (n->tick-w->tick>NAV_HISTORY || n->history[next].tick!=w->tick+1u) {
            w->active=n->replay_active=false; s->unlock(); return ESKF_STALE;
        }
        w->input=n->history[next];
        s->unlock();
        EskfResult r=eskf_predict(&w->filter,&w->input.imu);
        if (r!=ESKF_OK) return cancel(s,w,r);
        for (unsigned i=0;i<w->input.count;i++) {
            const NavObservation *o=&w->input.observations[i];
            r=o->magnetic ? eskf_mag(&w->filter,o->value) :
                o->pressure_trusted ? eskf_baro(&w->filter,o->value[0]) : ESKF_REJECTED;
            if (r!=ESKF_OK && r!=ESKF_REJECTED) return cancel(s,w,r);
        }
        save(&w->corrected[next],&w->filter); w->cursor=next; w->tick=w->input.tick;
    }
}
