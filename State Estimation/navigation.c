#include "navigation.h"
#include "airframe_calibration.h"
#include <math.h>
#include <string.h>

static void save(NavEstimate *out, const Eskf *f) {
    out->x=f->x; out->high_g=f->high_g; memcpy(out->p,f->p,sizeof out->p);
    out->baro_guard=f->baro_guard;
}
static void restore(Eskf *f, const NavEstimate *in) {
    f->x=in->x; f->high_g=in->high_g; memcpy(f->p,in->p,sizeof f->p);
    f->baro_guard=in->baro_guard;
}
bool nav_init(Navigation *n, const EskfConfig *c) {
    if (!n || !c) return false;
    EskfConfig copy=*c;
    memset(n,0,sizeof *n);
    return eskf_init(&n->filter,&copy) && eskf_init(&n->replay,&copy);
}
EskfResult nav_start(Navigation *n, uint32_t us) {
    if (!n || !n->filter.aligned) return ESKF_NOT_READY;
    if (n->count) return ESKF_INVALID;
    n->history[0]=(NavSlot){.time_us=us};
    save(&n->history[0].estimate,&n->filter);
    n->count=1;
    return ESKF_OK;
}
EskfResult nav_predict(Navigation *n, uint32_t us, const EskfImu *input) {
    if (!n || !input) return ESKF_INVALID;
    if (!n->count) return ESKF_NOT_READY;
    uint32_t elapsed=us-n->history[n->head].time_us;
    if (!elapsed || elapsed>20000u) return ESKF_STALE;
    EskfImu imu=*input; imu.dt=(float)elapsed*1.0e-6f;
    EskfResult result=eskf_predict(&n->filter,&imu);
    if (result!=ESKF_OK) return result;
    n->head=(n->head+1)%NAV_HISTORY;
    NavSlot *slot=&n->history[n->head];
    *slot=(NavSlot){.imu=imu,.time_us=us,.tick=++n->tick};
    save(&slot->estimate,&n->filter);
    if (n->count<NAV_HISTORY) n->count++;
    /* After the matched slot ages out, the retained time window itself
     * excludes this GNSS epoch and any older epoch. */
    if (n->have_gnss && n->tick-n->last_gnss_tick>=NAV_HISTORY) n->have_gnss=false;
    return ESKF_OK;
}
static EskfResult observation(Navigation *n, const NavObservation *o) {
    if (!n || !n->count) return ESKF_NOT_READY;
    NavSlot *s=&n->history[n->head];
    if (s->count==NAV_OBSERVATIONS) return ESKF_FULL;
    EskfResult result=o->magnetic ? eskf_mag(&n->filter,o->value) :
        o->pressure_trusted ? eskf_baro(&n->filter,o->value[0]) : ESKF_REJECTED;
    /* Keep rejected observations with provenance: only statistical rejection
     * may be reconsidered after a trajectory correction, never physical trust. */
    if (result==ESKF_OK || result==ESKF_REJECTED) {
        s->observations[s->count++]=*o;
        if (!o->magnetic) s->observations[s->count-1].pressure_trusted=
            o->pressure_trusted && !n->filter.baro_guard.blocked;
        save(&s->estimate,&n->filter);
    }
    return result;
}
EskfResult nav_baro(Navigation *n, float pa) {
    return nav_baro_qualified(n,pa,true);
}
EskfResult nav_baro_qualified(Navigation *n, float pa, bool trusted) {
    NavObservation o={.value={pa},.pressure_trusted=trusted}; return observation(n,&o);
}
EskfResult nav_mag(Navigation *n, const float raw[3]) {
    if (!raw) return ESKF_INVALID;
    NavObservation o={.magnetic=true}; memcpy(o.value,raw,sizeof o.value);
    return observation(n,&o);
}
EskfResult nav_gnss_begin(Navigation *n, uint32_t us, const float p[3], const float v[3], const float variance[6]) {
    if (!n || !p || !v || !variance) return ESKF_INVALID;
    if (!n->count) return ESKF_NOT_READY;
    if (n->replay_active) return ESKF_BUSY;
    if (n->have_gnss && (int32_t)(us-n->last_gnss_us)<=0) return ESKF_STALE;
    unsigned oldest=(n->head+NAV_HISTORY+1-n->count)%NAV_HISTORY;
    if ((int32_t)(us-n->history[oldest].time_us)<0 ||
        (int32_t)(n->history[n->head].time_us-us)<0) return ESKF_STALE;
    unsigned best=oldest; uint32_t distance=UINT32_MAX;
    for (unsigned i=0; i<n->count; i++) {
        unsigned ix=(oldest+i)%NAV_HISTORY;
        int32_t d=(int32_t)(n->history[ix].time_us-us);
        uint32_t magnitude=(uint32_t)(d<0 ? -d : d);
        if (magnitude<distance) { best=ix; distance=magnitude; }
    }
    if (distance>1500u) return ESKF_STALE;
    /* Copy references/configuration; only one rewind is in flight. */
    n->replay=n->filter;
    restore(&n->replay,&n->history[best].estimate);
    EskfResult result=eskf_gnss(&n->replay,p,v,variance);
    if (result!=ESKF_OK && result!=ESKF_REJECTED) return result;
    n->have_gnss=true; n->last_gnss_us=us; n->last_gnss_tick=n->history[best].tick;
    if (result==ESKF_REJECTED) return result;
    n->replay_start=n->replay_cursor=best;
    n->replay_tick=n->history[best].tick;
    n->replay_start_tick=n->replay_tick;
    save(&n->corrected[best],&n->replay);
    n->replay_active=true;
    return ESKF_OK;
}
EskfResult nav_replay_advance(Navigation *n, unsigned budget) {
    if (!n) return ESKF_INVALID;
    if (!n->replay_active) return ESKF_NOT_READY;
    if (n->tick-n->replay_tick>NAV_HISTORY) {
        n->replay_active=false; return ESKF_STALE;
    }
    while (n->replay_tick!=n->tick && budget--) {
        unsigned next=(n->replay_cursor+1)%NAV_HISTORY;
        NavSlot *s=&n->history[next];
        if (s->tick!=n->replay_tick+1u) { n->replay_active=false; return ESKF_STALE; }
        EskfResult result=eskf_predict(&n->replay,&s->imu);
        if (result!=ESKF_OK) { n->replay_active=false; return result; }
        for (unsigned i=0; i<s->count; i++) {
            const NavObservation *o=&s->observations[i];
            result=o->magnetic ? eskf_mag(&n->replay,o->value) :
                o->pressure_trusted ? eskf_baro(&n->replay,o->value[0]) : ESKF_REJECTED;
            if (result!=ESKF_OK && result!=ESKF_REJECTED) { n->replay_active=false; return result; }
        }
        save(&n->corrected[next],&n->replay);
        n->replay_cursor=next;
        n->replay_tick=s->tick;
    }
    if (n->replay_tick!=n->tick) return ESKF_BUSY;
    /* Already-replayed slots may age out while catching up. Commit only the
     * retained suffix, whose staged snapshots now include the GNSS correction. */
    unsigned first=n->tick-n->replay_start_tick>=NAV_HISTORY ? (n->head+1)%NAV_HISTORY : n->replay_start;
    for (unsigned i=first;;i=(i+1)%NAV_HISTORY) {
        n->history[i].estimate=n->corrected[i];
        if (i==n->head) break;
    }
    BaroGuard live_guard=n->filter.baro_guard;
    restore(&n->filter,&n->corrected[n->head]);
    baro_guard_preserve(&n->filter.baro_guard,&live_guard);
    n->history[n->head].estimate.baro_guard=n->filter.baro_guard;
    n->filter.last_nis=n->replay.last_nis;
    n->replay_active=false;
    return ESKF_OK;
}
static uint32_t u32(const uint8_t *p) {
    return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;
}
static bool valid_pvt(const uint8_t *p) {
    if (!p || p[20]!=3 || !(p[21]&1) || (p[78]&1)) return false;
    int32_t lat=(int32_t)u32(p+28), lon=(int32_t)u32(p+24);
    return lat>=-900000000 && lat<=900000000 && lon>=-1800000000 && lon<=1800000000 &&
           u32(p)<604800000u && u32(p+40)>0 && u32(p+44)>0 && u32(p+68)>0;
}
bool nav_origin_set(NavOrigin *o, const uint8_t pvt[92]) {
    if (!o || !valid_pvt(pvt)) return false;
    *o=(NavOrigin){.lat_e7=(int32_t)u32(pvt+28),.lon_e7=(int32_t)u32(pvt+24),
                   .height_mm=(int32_t)u32(pvt+32)};
    const float radians_per_e7=1.745329252e-9f, e2=0.00669437999f;
    float latitude=(float)o->lat_e7*radians_per_e7;
    o->sin_lat=sinf(latitude); o->cos_lat=cosf(latitude);
    o->prime_vertical_m=6378137.0f/sqrtf(1.0f-e2*o->sin_lat*o->sin_lat);
    o->height_m=(float)o->height_mm*0.001f;
    o->valid=true;
    return true;
}
bool nav_pvt_measurement(const NavOrigin *o, const uint8_t pvt[92], float p[3], float v[3], float var[6]) {
    if (!o || !o->valid || !p || !v || !var || !valid_pvt(pvt)) return false;
    int64_t dlon=(int64_t)(int32_t)u32(pvt+24)-o->lon_e7;
    if (dlon>1800000000LL) dlon-=3600000000LL;
    if (dlon<-1800000000LL) dlon+=3600000000LL;
    const float radians_per_e7=1.745329252e-9f, e2=0.00669437999f;
    float dlat=(float)((int64_t)(int32_t)u32(pvt+28)-o->lat_e7)*radians_per_e7;
    float longitude=(float)dlon*radians_per_e7;
    float sd=sinf(dlat), sh=sinf(0.5f*dlat), ch=-2.0f*sh*sh;
    float sl=sinf(longitude), lh=sinf(0.5f*longitude), cl=-2.0f*lh*lh;
    float ds=o->sin_lat*ch+o->cos_lat*sd, dc=o->cos_lat*ch-o->sin_lat*sd;
    float s=o->sin_lat+ds, c=o->cos_lat+dc;
    float d=sqrtf(1.0f-e2*s*s), d0=sqrtf(1.0f-e2*o->sin_lat*o->sin_lat);
    float dr=o->prime_vertical_m*e2*ds*(2.0f*o->sin_lat+ds)/(d*(d0+d));
    float dh=(float)((int64_t)(int32_t)u32(pvt+32)-o->height_mm)*0.001f;
    float radial=o->prime_vertical_m+o->height_m;
    float da=radial*dc+(dr+dh)*c;
    float horizontal=radial*o->cos_lat+da;
    float du=da+horizontal*cl, dv=horizontal*sl;
    float dw=(o->prime_vertical_m*(1.0f-e2)+o->height_m)*ds+((1.0f-e2)*dr+dh)*s;
    p[0]=-o->sin_lat*du+o->cos_lat*dw; p[1]=dv; p[2]=-o->cos_lat*du-o->sin_lat*dw;
    float h=fmaxf(0.1f,(float)u32(pvt+40)*0.001f);
    float a=fmaxf(0.1f,(float)u32(pvt+44)*0.001f);
    float speed=fmaxf(0.01f,(float)u32(pvt+68)*0.001f);
    float local[3];
    for (unsigned i=0; i<3; i++) { local[i]=(float)(int32_t)u32(pvt+48+4*i)*0.001f; var[i+3]=speed*speed; }
    /* Rotate receiver-local NED velocity into the fixed pad tangent plane. */
    v[0]=(1.0f+ch+o->sin_lat*s*cl)*local[0]+o->sin_lat*sl*local[1]+(-sd+o->sin_lat*c*cl)*local[2];
    v[1]=-s*sl*local[0]+(1.0f+cl)*local[1]-c*sl*local[2];
    v[2]=(sd+o->cos_lat*s*cl)*local[0]+o->cos_lat*sl*local[1]+(1.0f+ch+o->cos_lat*c*cl)*local[2];
    var[0]=var[1]=h*h; var[2]=a*a;
    return true;
}
bool nav_time_anchor(NavTime *c, const uint8_t pvt[92], uint32_t pps, uint32_t now) {
    if (!c || !pvt || (pvt[11]&7)!=7 || u32(pvt)>=604800000u || u32(pvt)%1000u ||
        now-pps>65000u) return false;
    if (c->valid) {
        uint32_t delta=(u32(pvt)+604800000u-c->itow_ms)%604800000u;
        if (!delta || delta>302400000u) { c->candidate=false; return false; }
        int32_t drift=(int32_t)((pps-c->pps_us)-delta*1000u);
        int32_t tolerance=2000+(int32_t)(delta/10u); /* 100 ppm holdover */
        if (delta>600000u || drift < -tolerance || drift > tolerance) {
            /* Never replace a fresh anchor because of a disagreeing packet.
             * Once stale, require consecutive PPS/time pairs; a single bad
             * resolved-time packet cannot retime navigation. */
            if (now-c->pps_us<=1500000u) return false;
            uint32_t step=(u32(pvt)+604800000u-c->candidate_itow_ms)%604800000u;
            int32_t candidate_drift=(int32_t)((pps-c->candidate_pps_us)-step*1000u);
            if (!c->candidate || !step || step>2000u || candidate_drift < -2200 || candidate_drift > 2200) {
                c->candidate=true; c->candidate_pps_us=pps; c->candidate_itow_ms=u32(pvt);
                return false;
            }
        }
    }
    *c=(NavTime){.pps_us=pps,.itow_ms=u32(pvt),.valid=true};
    return true;
}
bool nav_time_epoch(const NavTime *c, uint32_t itow, uint32_t now, uint32_t *epoch) {
    if (!c || !c->valid || !epoch || itow>=604800000u || now-c->pps_us>1500000u) return false;
    uint32_t delta=(itow+604800000u-c->itow_ms)%604800000u;
    if (delta>1000u) return false;
    uint32_t stamp=c->pps_us+delta*1000u;
    if ((int32_t)(now-stamp)<0 || now-stamp>65000u) return false;
    *epoch=stamp;
    return true;
}
void nav_lsm_body(const int32_t g[3], const int32_t a[3], EskfImu *u) {
    const float gyro_scale=0.07f*0.01745329252f, accel_scale=0.000488f*ESKF_GRAVITY;
    for (unsigned i=0; i<3; i++) {
        float sign=i==0 ? 1.0f : -1.0f;
        u->gyro[i]=sign*(float)g[i]*gyro_scale;
        u->lsm[i]=(sign*(float)a[i]*accel_scale-atlas_lsm_accel_offset[i])*atlas_lsm_accel_scale[i];
    }
}
void nav_adxl_body(const int32_t raw[3], float out[3]) {
    for (unsigned i=0; i<3; i++) out[i]=((i==1 ? 1.0f : -1.0f)*(float)raw[i]*0.049f*ESKF_GRAVITY-
                                      atlas_adxl_accel_offset[i])*atlas_adxl_accel_scale[i];
}
void nav_mmc_body(const int32_t raw[3], float out[3]) {
    out[0]=-((float)raw[1]-131072.0f)*(100.0f/16384.0f);
    out[1]=-((float)raw[0]-131072.0f)*(100.0f/16384.0f);
    out[2]=-((float)raw[2]-131072.0f)*(100.0f/16384.0f);
}
