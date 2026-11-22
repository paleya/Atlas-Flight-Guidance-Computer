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
    puts("Preemptible replay matches immediate fusion; reset, wrap and expiry remain transactional");
    return 0;
}
