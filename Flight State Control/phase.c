#include "phase.h"
#include "stationary.h"
#include <math.h>

void launch_sample(LaunchWindow *w, FlightMotion *m, bool pad) {
    bool continuous=w->last_ms && m->time_ms>w->last_ms && m->time_ms-w->last_ms<=3;
    if (!pad) w->pending=false;
    else if (m->valid && m->axial_force>24.516625f) {
        if (!w->pending || !continuous) { w->start_ms=m->time_ms; w->pending=true; }
        if (m->time_ms-w->start_ms>=20) { w->seen=true; w->launch_ms=m->time_ms; }
    } else w->pending=false;
    w->last_ms=m->time_ms;
    m->launch_seen=w->seen && m->time_ms-w->launch_ms<=1500;
    m->launch_ms=w->launch_ms;
}
static bool held(Observer *o,bool evidence,uint64_t now,unsigned duration) {
    if (!evidence) { o->candidate=false; return false; }
    if (!o->candidate) { o->candidate=true; o->candidate_since=now; }
    return now-o->candidate_since>=duration;
}
/* Same rule as held(), on a timer of its own: true once `evidence` has been true on every
 * call for `duration` ms. held() keeps one timer for the whole machine, so it suits a stage
 * that asks one question. A stage with several alternatives gives each its own timer:
 *
 *     bool a=held_on(&o->apogee_hold[0],first_case,t,450u);
 *     bool b=held_on(&o->apogee_hold[1],second_case,t,600u);
 *     if (a || b) o->phase=DESCENT;
 *
 * Call every timer on every sample, and store the results before combining them: a timer
 * that is skipped (inside an else, or after || has already succeeded) keeps an old start
 * time and can fire late. Put each validity check inside the evidence itself. */
static inline bool held_on(Hold *h,bool evidence,uint64_t now,unsigned duration) {
    if (!evidence) { h->running=false; return false; }
    if (!h->running) { h->running=true; h->since=now; }
    return now-h->since>=duration;
}

static int32_t filtered_pressure(const Observer *o) {
    int32_t a = o->pressures[0], b = o->pressures[1], c = o->pressures[2];
    if (a > b) { int32_t swap = a; a = b; b = swap; }
    return c < a ? a : c > b ? b : c;
}
static double height(int32_t pa, double reference) {
    return 44330.0 * (1.0 - pow(pa / reference, 0.19029496));
}
void observer_init(Observer *o) {
    *o = (Observer){.phase = CALIBRATION};
}
bool observer_zero(Observer *o, int32_t p) {
    if (o->phase != CALIBRATION || p < 10000 || p > 120000) {
        return false;
    }
    o->reference_pa = p;
    o->explicit_reference = true;
    o->relative_m = 0;
    o->peak_m = 0;
    o->votes = 0;
    return true;
}
bool observer_pad(Observer *o) {
    if (o->phase != CALIBRATION || o->pressure_count < 3) {
        return false;
    }
    if (!o->explicit_reference) {
        o->reference_pa = filtered_pressure(o);
        o->relative_m = 0;
    }
    o->phase = ON_PAD;
    o->votes = 0;
    o->candidate=o->trends_valid=o->have_pad_gnss=false;
    o->nav_seen=o->tilt_over=o->tilt_candidate=o->seen_upward=false;
    o->descent_epochs=0;
    return true;
}
bool observer_recover(Observer *o) {
    if (o->phase != LANDED) {
        return false;
    }
    o->phase = RECOVERED;
    return true;
}
static bool recent(const Record *r, Kind kind, uint64_t now, unsigned max_age) {
    return r && r->kind == kind && r->uptime_ms <= now && now - r->uptime_ms <= max_age;
}
void apogee_report(Record *r, double peak_m, uint64_t now, const Record *gnss) {
    *r = (Record){.kind = APOGEE_REPORT, .value = {(int32_t)lround(1000 * peak_m), 0, -1}};
    if (recent(gnss, GNSS, now, 2000) && gnss_fix_3d(gnss->pvt)) {
        r->value[1] = 1;
        r->value[2] = (int32_t)(now - gnss->uptime_ms);
        for (unsigned i = 0; i < 3; i++)
            r->value[3 + i] = (int32_t)read_u32le(gnss->pvt + 48 + 4*i);
    }
}
/* Repeated packets from a frozen GNSS epoch cannot keep a landing window alive. */
static bool stationary_fix(Observer *o, uint64_t t, const Record *fix) {
    if (!recent(fix, GNSS, t, 2000) || !gnss_fix_3d(fix->pvt)) return false;
    const uint8_t *p = fix->pvt;
    uint32_t tow = read_u32le(p);
    if (!o->have_epoch || tow != o->fix_tow) {
        uint32_t step = (tow + 604800000u - o->fix_tow) % 604800000u;
        if (o->have_epoch && step > 2000) o->landing_window = false;
        o->fix_tow = tow;
        o->epoch_ms = fix->uptime_ms;
        o->have_epoch = true;
    }
    double n = (int32_t)read_u32le(p + 48), e = (int32_t)read_u32le(p + 52);
    double d = (int32_t)read_u32le(p + 56);
    return t - o->epoch_ms <= 2000 && n*n + e*e + d*d <= 1500.0 * 1500.0 &&
           read_u32le(p + 40) <= 5000 && read_u32le(p + 44) <= 8000 &&
           read_u32le(p + 68) <= 1000;
}
/* Stillness for landing, on raw IMU counts. The raw gyro carries each unit's rest offset: the
 * flight unit reads 44 to 46 counts (about 3 deg/s) on its roll axis at rest (bench, 2026-11-30),
 * which the +-40 count calibration limit of stationary_motion() never accepts, so Landed was
 * never declared. Landing also needs a stationary GNSS fix and a 2.5 m height window held for
 * 20 s, so the gyro only has to rule out tumbling: +-150 counts, about 10 deg/s. */
static bool landed_still(const int32_t g[3], const int32_t a[3]) {
    int64_t norm2 = 0;
    for (unsigned i = 0; i < 3; i++) norm2 += (int64_t)a[i] * a[i];
    if (norm2 < 1700LL * 1700 || norm2 > 2400LL * 2400) return false;
    for (unsigned i = 0; i < 3; i++) if (g[i] < -150 || g[i] > 150) return false;
    return true;
}
static bool landed(Observer *o, uint64_t t, double h, const Record *imu, const Record *fix) {
    if (!recent(imu, IMU, t, 250) || !landed_still(imu->value + 1, imu->value + 4) ||
        !stationary_fix(o, t, fix)) {
        o->landing_window = false;
        return false;
    }
    int32_t lat = (int32_t)read_u32le(fix->pvt + 28), lon = (int32_t)read_u32le(fix->pvt + 24);
    int32_t msl = (int32_t)read_u32le(fix->pvt + 36);
    double north = (lat - (double)o->landing_lat) * 0.011132;
    double east = remainder(lon - (double)o->landing_lon, 3600000000.0) *
                  0.011132 * cos(lat * 1.74532925199433e-9);
    o->window_low = fmin(o->window_low, h);
    o->window_high = fmax(o->window_high, h);
    if (!o->landing_window || o->window_high - o->window_low > 2.5 ||
        north*north + east*east > 25.0 || fabs(msl - (double)o->landing_msl) > 5000) {
        o->landing_window = true;
        o->since_ms = t;
        o->window_low = o->window_high = h;
        o->landing_lat = lat;
        o->landing_lon = lon;
        o->landing_msl = msl;
    }
    return t - o->since_ms >= 20000;
}
/* Cache navigation evidence by epoch, not packet arrival. Repeated packets must
 * not create independent votes or refresh a frozen receiver's age. */
static bool navigation_evidence(Observer *o,const Record *fix,uint64_t t) {
    if (!recent(fix,GNSS,t,300) || !gnss_fix_3d(fix->pvt) ||
        !read_u32le(fix->pvt+40) || !read_u32le(fix->pvt+44) || !read_u32le(fix->pvt+68) ||
        read_u32le(fix->pvt+40)>5000u || read_u32le(fix->pvt+44)>8000u ||
        read_u32le(fix->pvt+68)>1000u) { o->descent_epochs=0; return false; }
    uint32_t tow=read_u32le(fix->pvt);
    if (tow>=604800000u) { o->descent_epochs=0; return false; }
    if (o->nav_seen && tow==o->nav_tow) {
        if (t-o->nav_epoch_ms>300u) { o->descent_epochs=0; return false; }
        return true;
    }
    uint32_t step=(tow+604800000u-o->nav_tow)%604800000u;
    if (o->nav_seen && step>302400000u) { o->descent_epochs=0; return false; }
    if (!o->nav_seen || step>1000u) o->descent_epochs=0;
    float h=(float)(int32_t)read_u32le(fix->pvt+36)*0.001f;
    float vd=(float)(int32_t)read_u32le(fix->pvt+56)*0.001f;
    float accuracy=fmaxf(0.5f,(float)read_u32le(fix->pvt+44)*0.001f);
    float speed_accuracy=fmaxf(0.1f,(float)read_u32le(fix->pvt+68)*0.001f);
    if (o->nav_seen && step<=1000u) {
        float seconds=(float)step*0.001f;
        float expected=-0.5f*(vd+o->nav_vd)*seconds;
        float allowance=fmaxf(3.0f,3.0f*(accuracy+o->nav_accuracy))+15.0f*seconds*seconds;
        if (fabsf((h-o->nav_height)-expected)>allowance) { o->descent_epochs=0; return false; }
    }
    if (!o->nav_seen || step>1000u) {
        /* After a receiver outage, establish a new peak; old altitude evidence
         * cannot certify a new trajectory after an unobserved interval. */
        o->gnss_peak_m=h; o->gnss_peak_lower_m=h-2.0f*accuracy;
    }
    o->nav_seen=true; o->nav_tow=tow; o->nav_epoch_ms=fix->uptime_ms;
    o->nav_height=h; o->nav_vd=vd; o->nav_accuracy=accuracy; o->nav_speed_accuracy=speed_accuracy;
    o->gnss_peak_m=fmaxf(o->gnss_peak_m,h);
    o->gnss_peak_lower_m=fmaxf(o->gnss_peak_lower_m,h-2.0f*accuracy);
    /* Start the observation window on confidence-positive vertical velocity.
     * Position must subsequently prove a fall from both this window and peak;
     * spending the same position uncertainty twice in sequence adds delay but
     * no independent evidence. Rising/static positions cannot satisfy it. */
    bool velocity_descent=vd>fmaxf(0.5f,2.0f*speed_accuracy);
    if (!velocity_descent) o->descent_epochs=0;
    else {
        if (!o->descent_epochs) {
            o->descent_first_ms=t; o->descent_first_height=h; o->descent_first_accuracy=accuracy;
        }
        if (o->descent_epochs<1000000u) o->descent_epochs++;
    }
    return true;
}
static bool airborne_phase(Phase p) {
    return p==BOOST || p==COAST || p==APOGEE || p==DESCENT;
}
bool observer_sample(Observer *o, uint64_t t, int32_t p, const Record *imu, const Record *gnss) {
    o->filtered_valid=false;
    if (o->have_sample && t<=o->last_ms) return false;
    uint64_t elapsed=o->have_sample ? t-o->last_ms : 0;
    float dt=(float)elapsed*0.001f;
    o->have_sample=true; o->last_ms=t;
    bool pressure=p>=10000 && p<=120000;
    bool airborne=airborne_phase(o->phase);
    bool motion=o->motion.valid && o->motion.time_ms<=t && t-o->motion.time_ms<=100 &&
        isfinite(o->motion.axial_force) && isfinite(o->motion.nose_down) &&
        fabsf(o->motion.nose_down)<=1.001f && isfinite(o->motion.rate_norm) && o->motion.rate_norm>=0.0f;
    for (unsigned i=0;i<3;i++) motion=motion && isfinite(o->motion.velocity[i]) && isfinite(o->motion.acceleration[i]);
    bool fix=navigation_evidence(o,gnss,t);
    float gnss_h=o->nav_height, gnss_vd=o->nav_vd;
    if (o->phase==ON_PAD && fix && !o->have_pad_gnss && pressure) {
        o->pad_gnss_m=gnss_h; o->pad_gnss_accuracy=o->nav_accuracy;
        o->pad_baro_m=(float)height(p,o->reference_pa ? o->reference_pa : p);
        o->gnss_peak_m=gnss_h; o->gnss_peak_lower_m=gnss_h-2.0f*o->nav_accuracy;
        o->have_pad_gnss=true;
    }
    /* Use 3-D speed for pressure risk; apogee below uses vertical motion only.
     * A fresh receiver can veto pressure even if the inertial speed is biased low. */
    float speed=motion ? hypotf(hypotf(o->motion.velocity[0],o->motion.velocity[1]),o->motion.velocity[2]) : NAN;
    if (recent(gnss,GNSS,t,300) && gnss_fix_3d(gnss->pvt)) {
        float n=(float)(int32_t)read_u32le(gnss->pvt+48)*0.001f;
        float e=(float)(int32_t)read_u32le(gnss->pvt+52)*0.001f;
        float d=(float)(int32_t)read_u32le(gnss->pvt+56)*0.001f;
        float gspeed=hypotf(hypotf(n,e),d);
        speed=isfinite(speed) ? fmaxf(speed,gspeed) : gspeed;
    }
    if (!airborne && !isfinite(speed)) speed=0.0f; /* Stationary pad setup precedes alignment. */
    bool trusted=baro_guard_step(&o->baro_guard,pressure ? speed : NAN,dt);
    if (pressure && !o->reference_pa) o->reference_pa=p;
    double h=pressure ? height(p,o->reference_pa) : o->relative_m;
    if (pressure) o->relative_m=h; /* Raw diagnostic; not evidence until qualified. */
    if (airborne && trusted && o->have_pad_gnss && fix) {
        float expected=o->pad_baro_m+gnss_h-o->pad_gnss_m;
        float allowance=fmaxf(25.0f,3.0f*(o->nav_accuracy+o->pad_gnss_accuracy));
        if (fabs(h-expected)>allowance) trusted=false;
    }
    if (airborne && trusted && o->pressure_recovery_pending && (!o->have_pad_gnss || !fix)) trusted=false;
    if (airborne && trusted && o->have_pressure_height && t-o->pressure_height_ms<=250u && motion) {
        float step_dt=(float)(t-o->pressure_height_ms)*0.001f;
        float limit=4.0f+2.0f*fabsf(o->motion.velocity[2])*step_dt+25.0f*step_dt*step_dt;
        if (fabs(h-o->last_pressure_height)>limit) trusted=false;
    }
    if (!trusted || !pressure) {
        if (airborne) { o->pressure_peak_incomplete=true; o->pressure_recovery_pending=true; }
        o->pressure_count=o->pressure_index=0; o->baro_trends_valid=false; o->have_pressure_height=false;
        o->landing_window=false;
        if (!o->baro_guard.blocked) { o->baro_guard.blocked=true; o->baro_guard.clear_s=0; }
    } else {
        o->pressures[o->pressure_index]=p; o->pressure_index=(o->pressure_index+1)%3;
        if (o->pressure_count<3) o->pressure_count++;
        o->last_pressure_height=(float)h; o->pressure_height_ms=t; o->have_pressure_height=true;
        if (o->pressure_count==3) {
            h=height(filtered_pressure(o),o->reference_pa);
            uint64_t gap=t-o->baro_trend_ms;
            if (!o->baro_trends_valid || !gap || gap>250u) { o->smooth_baro=(float)h; o->baro_rate=0; }
            else {
                float bt=(float)gap*0.001f, gain=bt/(0.15f+bt), old=o->smooth_baro;
                o->smooth_baro+=gain*((float)h-o->smooth_baro);
                o->baro_rate+=gain*((o->smooth_baro-old)/bt-o->baro_rate);
            }
            o->baro_trend_ms=t; o->baro_trends_valid=o->filtered_valid=true;
            o->pressure_recovery_pending=false;
        }
    }
    o->pressure_trusted=trusted && pressure;
    uint64_t trend_elapsed=t-o->trend_ms;
    if (!o->trends_valid || !trend_elapsed || trend_elapsed>250u || !motion) {
        o->smooth_vd=o->motion.velocity[2]; o->smooth_ad=o->motion.acceleration[2];
        o->smooth_axial=o->motion.axial_force; o->candidate=false;
    } else {
        float mt=(float)trend_elapsed*0.001f, a=mt/(0.15f+mt);
        o->smooth_vd+=a*(o->motion.velocity[2]-o->smooth_vd);
        o->smooth_ad+=a*(o->motion.acceleration[2]-o->smooth_ad);
        o->smooth_axial+=a*(o->motion.axial_force-o->smooth_axial);
    }
    o->trend_ms=t; o->trends_valid=motion;
    /* Gyro-propagated quaternion nose direction is corroboration/telemetry only:
     * a tilted rocket may still be ascending, and one can descend nose-up. */
    if (motion && o->motion.nose_down< -0.5f) o->seen_upward=true;
    if (motion && o->seen_upward && o->motion.nose_down> -0.1f) {
        if (!o->tilt_candidate) { o->tilt_candidate=true; o->tilt_since_ms=t; }
        if (t-o->tilt_since_ms>=200u) o->tilt_over=true;
    } else o->tilt_candidate=false;
    Phase before=o->phase;
    switch (before) {
    case ON_PAD:
        if (held(o,motion && o->motion.launch_seen && fix && o->have_pad_gnss && o->filtered_valid &&
                 gnss_h>o->pad_gnss_m+2.0f && gnss_vd< -1.0f && h>3.0 &&
                 o->smooth_vd< -3.0f && o->motion.nose_down< -0.25f,t,40)) {
            o->phase=BOOST; o->peak_m=h; o->peak_speed=-o->smooth_vd;
        }
        break;
    case BOOST:
        if (o->filtered_valid && h>o->peak_m) o->peak_m=h;
        if (-o->smooth_vd>o->peak_speed) o->peak_speed=-o->smooth_vd;
        if (held(o,motion && o->smooth_axial<9.80665f && o->smooth_ad>1.0f &&
                 o->smooth_vd< -3.0f && -o->smooth_vd<o->peak_speed-1.0f,t,150)) o->phase=COAST;
        break;
    case COAST:
        /* switch to apogee when:
            - rocket reaches max altitude
                - barometric altitude doesn't increase
                - GNSS altitude doesn't increase
            - acceleration changes
            - gyroscopic orientation
            - state estimated velocity change */
        
        // case 1: subsonic eskf + qualified baro
        bool quarantined=!o->pressure_trusted || !o->baro_trends_valid;
        if (o->filtered_valid) {
            if (h > o->peak_m) o->peak_m=h;
            else if(held(o, !quarantined && h < (o->peak_m - 2.5) && -o->motion.velocity[2] < -0.5 && (-gnss_vd < 0 || !recent(gnss,GNSS,t,250)),
            t,450u)) o->phase=APOGEE;
        }

        // case 3: gnss-lost + eskf + baro
        bool gnss_lost = !recent(gnss, GNSS, t, 2000);
        if(held(o, gnss_lost && -o->motion.velocity[2] < -0.5 && (-o->smooth_vd < -0.5), t, 600u)) {
            o->phase=APOGEE;
        }

        // case ?: lifted from case ASCENT
        /*bool navigation_descent=fix && o->descent_epochs>=3 && t-o->descent_first_ms>=200u &&
            gnss_vd>fmaxf(0.5f,2.0f*o->nav_speed_accuracy) &&
            gnss_h+2.0f*o->nav_accuracy<o->gnss_peak_lower_m-0.5f &&
            gnss_h+2.0f*o->nav_accuracy<o->descent_first_height-2.0f*o->descent_first_accuracy-0.5f;
        bool baro_descent=o->filtered_valid && o->baro_rate<0.5f && h<o->peak_m-1.0;
        if (held(o,motion && o->smooth_vd>0.5f && o->smooth_ad> -2.0f && navigation_descent &&
                 (quarantined || baro_descent),t,500u)) {
            o->phase=APOGEE; o->landing_window=false;
        }*/

        // case 4: eskf faulted fallback (coherent gnss descent or gnss lost with clear barometric descent)
        if(held(o, !gnss_lost && -gnss_vd < -0.5 && (-o->smooth_vd < -0.5 || quarantined)
            || (gnss_lost && h < (o->peak_m) - 5), t, 800u)) {
            o->phase=APOGEE;
        }

        // case 5: dual-outage inertial fallback
        // we have quarantined and gnss_lost above already
        if(held(o, gnss_lost && quarantined && o->motion.valid && -o->motion.velocity[2] < -5 && o->motion.nose_down >= 0, t, 1000u)) {
            o->phase=APOGEE;
        }
        break;
    case APOGEE:
        // launch parachute
        o->phase=DESCENT;
    case DESCENT:
        if (o->filtered_valid && landed(o,t,h,imu,gnss)) o->phase=LANDED;
        break;
    default: break;
    }
    if (before!=o->phase) {
        o->votes=0; o->candidate=false;
        for (unsigned i=0;i<APOGEE_HOLDS;i++) o->apogee_hold[i].running=false;
    }
    return before!=o->phase;
}
