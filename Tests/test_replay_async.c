#include "replay_async.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"async replay line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static Navigation live, reference;
static NavReplayWorker worker;
static volatile uint32_t generation=1;
static unsigned locked, unlock_count, inject_ticks, reset_after;
static bool injecting;
static const EskfImu rest={.lsm={0,0,-ESKF_GRAVITY},.dt=0.001f};
static const float field[3]={23,0,41}, p[3]={0.2f,-0.3f,0.1f}, v[3]={0.1f,-0.1f,0.02f};
static const float var[6]={1,1,2,0.1f,0.1f,0.1f};
static void init(Navigation *n) {
    EskfConfig c; eskf_default_config(&c); CHECK(nav_init(n,&c));
    for (unsigned i=0;i<2000;i++) eskf_align(&n->filter,&n->alignment,&rest,field,101325,288.15f);
    CHECK(nav_start(n,UINT32_MAX-50000u)==ESKF_OK);
}
static void tick(Navigation *n) {
    CHECK(nav_predict(n,n->history[n->head].time_us+1042u,&rest)==ESKF_OK);
    if (n->tick%5u==0u) {
        CHECK(nav_baro(n,101324.0f)==ESKF_OK);
        CHECK(nav_mag(n,field)==ESKF_OK);
    }
}
static void lock(void) { CHECK(!locked); locked=1; }
static void unlock(void) {
    CHECK(locked); locked=0; unlock_count++;
    if (injecting && inject_ticks && unlock_count%2u==0u) {
        inject_ticks--; tick(&live); tick(&reference);
    }
    if (reset_after && unlock_count==reset_after) { generation++; init(&live); }
}
static const NavShared shared={&live,&generation,lock,unlock};
static void same(void) {
    CHECK(memcmp(&live.filter.x,&reference.filter.x,sizeof(EskfState))==0);
    CHECK(memcmp(live.filter.p,reference.filter.p,sizeof live.filter.p)==0);
    CHECK(!worker.active && !live.replay_active && !locked);
    for (unsigned i=0;i<live.count;i++) {
        /* Compare all retained post-GNSS history snapshots, not only the head. */
        unsigned ix=(live.head+NAV_HISTORY-i)%NAV_HISTORY;
        if (live.history[ix].tick>=worker.start_tick)
            CHECK(memcmp(&live.history[ix].estimate,&reference.history[ix].estimate,sizeof(NavEstimate))==0);
    }
}
static void quarantine_replay(void) {
    injecting=false; reset_after=0; worker=(NavReplayWorker){0}; init(&live); init(&reference);
    live.filter.config.gate_gnss=reference.filter.config.gate_gnss=1e9f;
    live.filter.x.v[0]=reference.filter.x.v[0]=219.0f;
    live.history[0].estimate.x=live.filter.x;
    reference.history[0].estimate.x=reference.filter.x;
    uint32_t epoch=live.history[0].time_us;
    EskfImu accelerating=rest; accelerating.lsm[0]=100.0f;
    for (unsigned i=1;i<=30;i++) {
        CHECK(nav_predict(&live,epoch+i*1000u,&accelerating)==ESKF_OK);
        CHECK(nav_predict(&reference,epoch+i*1000u,&accelerating)==ESKF_OK);
        if (i>20) {
            CHECK(nav_baro(&live,101300)==ESKF_REJECTED);
            CHECK(!live.history[live.head].observations[0].pressure_trusted);
        }
    }
    const float position[3]={0}, velocity[3]={190,0,0};
    const float variance[6]={1,1,1,0.0001f,0.0001f,0.0001f};
    CHECK(nav_gnss_begin(&reference,epoch,position,velocity,variance)==ESKF_OK);
    CHECK(nav_replay_advance(&reference,64)==ESKF_OK);
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,position,velocity,variance)==ESKF_OK);
    CHECK(!worker.filter.baro_guard.blocked);
    while (worker.active) {
        EskfResult r=nav_async_advance(&shared,&worker,8);
        CHECK(r==ESKF_OK || r==ESKF_BUSY);
    }
    same();
    CHECK(live.filter.baro_guard.blocked);
    /* A snapshot must rewind the dwell clock as well as x/P. */
    init(&live); worker=(NavReplayWorker){0}; epoch=live.history[0].time_us;
    live.filter.baro_guard=(BaroGuard){.blocked=true,.clear_s=0.5f};
    live.history[0].estimate.baro_guard=live.filter.baro_guard;
    CHECK(nav_predict(&live,epoch+1000u,&rest)==ESKF_OK);
    const float zero[3]={0};
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,zero,zero,variance)==ESKF_OK);
    CHECK(worker.filter.baro_guard.blocked && fabsf(worker.filter.baro_guard.clear_s-0.5f)<1e-6f);
    CHECK(nav_async_advance(&shared,&worker,8)==ESKF_OK);
    CHECK(live.filter.baro_guard.blocked && fabsf(live.filter.baro_guard.clear_s-0.501f)<1e-6f);
    /* A low-speed estimate must still honor the observer's pressure exclusion. */
    init(&live); init(&reference); worker=(NavReplayWorker){0}; epoch=live.history[0].time_us;
    for (unsigned i=1;i<=20;i++) {
        CHECK(nav_predict(&live,epoch+i*1000u,&rest)==ESKF_OK);
        CHECK(nav_predict(&reference,epoch+i*1000u,&rest)==ESKF_OK);
        if (i%5==0) CHECK(nav_baro_qualified(&live,101300,false)==ESKF_REJECTED);
    }
    CHECK(!live.filter.baro_guard.blocked);
    CHECK(nav_gnss_begin(&reference,epoch,zero,zero,variance)==ESKF_OK);
    CHECK(nav_replay_advance(&reference,64)==ESKF_OK);
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,zero,zero,variance)==ESKF_OK);
    while (worker.active) {
        EskfResult r=nav_async_advance(&shared,&worker,8);
        CHECK(r==ESKF_OK || r==ESKF_BUSY);
    }
    same();
}
static void gnss_ordering_expiry(void) {
    const float outlier[3]={10000.0f,0,0};
    for (unsigned rejected=0;rejected<2;rejected++) {
        worker=(NavReplayWorker){0}; init(&live); init(&reference);
        tick(&live); tick(&reference);
        uint32_t previous=live.history[live.head].time_us;
        tick(&live); tick(&reference);
        uint32_t epoch=live.history[live.head].time_us;
        const float *position=rejected ? outlier : p;
        EskfResult expected=rejected ? ESKF_REJECTED : ESKF_OK;
        CHECK(nav_gnss_begin(&reference,epoch,position,v,var)==expected);
        CHECK(nav_async_begin(&shared,&worker,generation,epoch,position,v,var)==expected);
        if (!rejected) {
            CHECK(nav_replay_advance(&reference,0)==ESKF_OK);
            CHECK(nav_async_advance(&shared,&worker,0)==ESKF_OK);
        }
        CHECK(nav_gnss_begin(&reference,epoch,p,v,var)==ESKF_STALE);
        CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_STALE);
        CHECK(nav_gnss_begin(&reference,previous,p,v,var)==ESKF_STALE);
        CHECK(nav_async_begin(&shared,&worker,generation,previous,p,v,var)==ESKF_STALE);
        for (unsigned i=0;i<NAV_HISTORY;i++) { tick(&live); tick(&reference); }

        /* Model a healthy recent window after a long GNSS outage without
         * integrating millions of unrelated IMU updates in this fixture. */
        for (unsigned i=0;i<NAV_HISTORY;i++) {
            live.history[i].time_us+=UINT32_C(1)<<31;
            reference.history[i].time_us+=UINT32_C(1)<<31;
        }
        epoch=live.history[live.head].time_us;
        CHECK(nav_gnss_begin(&reference,epoch,p,v,var)==ESKF_OK);
        CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_OK);
        CHECK(nav_replay_advance(&reference,0)==ESKF_OK);
        CHECK(nav_async_advance(&shared,&worker,0)==ESKF_OK);
        same();
    }
    /* The motion owner retires the matched slot during the GNSS update.
     * Catch-up can still succeed, but that old epoch needs no ordering state. */
    worker=(NavReplayWorker){0}; init(&live); init(&reference);
    uint32_t epoch=live.history[0].time_us;
    for (unsigned i=1;i<NAV_HISTORY;i++) { tick(&live); tick(&reference); }
    inject_ticks=1; injecting=true;
    if (!(unlock_count%2u)) unlock_count++;
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_OK);
    injecting=false;
    CHECK(live.tick==NAV_HISTORY && !live.have_gnss);
    CHECK(nav_async_advance(&shared,&worker,NAV_HISTORY)==ESKF_OK);
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_STALE);
}
int main(void) {
    for (unsigned lag=35;lag<=60;lag+=25) {
        injecting=false; reset_after=0; worker=(NavReplayWorker){0}; init(&live); init(&reference);
        for (unsigned i=0;i<100;i++) { tick(&live); tick(&reference); }
        uint32_t epoch=live.history[live.head].time_us;
        CHECK(nav_gnss_begin(&reference,epoch,p,v,var)==ESKF_OK);
        CHECK(nav_replay_advance(&reference,1)==ESKF_OK);
        for (unsigned i=0;i<lag;i++) { tick(&live); tick(&reference); }
        inject_ticks=30; injecting=true;
        CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_OK);
        unsigned calls=0;
        while (worker.active && calls++<100) {
            EskfResult r=nav_async_advance(&shared,&worker,8);
            CHECK(r==ESKF_OK || r==ESKF_BUSY);
        }
        injecting=false; same();
        CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_STALE);
    }
    /* Reset preempts GNSS arithmetic after the snapshot: old session must never commit. */
    init(&live); worker=(NavReplayWorker){0};
    for (unsigned i=0;i<40;i++) tick(&live);
    reset_after=unlock_count+1;
    CHECK(nav_async_begin(&shared,&worker,generation,live.history[live.head].time_us,p,v,var)==ESKF_STALE);
    CHECK(live.tick==0 && !worker.active && live.filter.x.p[0]==0.0f);
    reset_after=0;
    for (unsigned i=0;i<40;i++) tick(&live);
    uint32_t epoch=live.history[(live.head+NAV_HISTORY-30)%NAV_HISTORY].time_us;
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_OK);
    reset_after=unlock_count+1;
    CHECK(nav_async_advance(&shared,&worker,8)==ESKF_STALE);
    CHECK(live.tick==0 && !worker.active && live.filter.x.p[0]==0.0f);
    reset_after=0;
    CHECK(nav_async_begin(&shared,&worker,generation-1,epoch,p,v,var)==ESKF_STALE);
    /* Expired unread IMU slots do not partially modify the live state. */
    for (unsigned i=0;i<40;i++) tick(&live);
    epoch=live.history[(live.head+NAV_HISTORY-30)%NAV_HISTORY].time_us;
    CHECK(nav_async_begin(&shared,&worker,generation,epoch,p,v,var)==ESKF_OK);
    for (unsigned i=0;i<40;i++) tick(&live);
    EskfState saved=live.filter.x;
    CHECK(nav_async_advance(&shared,&worker,8)==ESKF_STALE);
    CHECK(memcmp(&saved,&live.filter.x,sizeof saved)==0 && !live.replay_active);
    quarantine_replay();
    gnss_ordering_expiry();
    puts("Preemptible replay matches immediate fusion; physical pressure quarantine survives rewind and commit");
    return 0;
}
