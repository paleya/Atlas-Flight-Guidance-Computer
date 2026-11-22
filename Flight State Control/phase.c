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
static bool landed(Observer *o, uint64_t t, double h, const Record *imu, const Record *fix) {
    if (!recent(imu, IMU, t, 250) || !stationary_motion(imu->value + 1, imu->value + 4) ||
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
bool observer_sample(Observer *o, uint64_t t, int32_t p, const Record *imu, const Record *gnss) {
    if (o->have_sample && t <= o->last_ms) {
        return false;
    }
    if (p < 10000 || p > 120000 || (o->have_sample && t - o->last_ms > 1500)) {
        o->votes = o->pressure_count = o->pressure_index = 0;
        o->landing_window = false;
        if (p < 10000 || p > 120000) return false;
    }
    if (!o->reference_pa) {
        o->reference_pa = p;
    }
    o->pressures[o->pressure_index] = p;
    o->pressure_index = (o->pressure_index + 1) % 3;
    if (o->pressure_count < 3) o->pressure_count++;
    o->have_sample = true;
    o->last_ms = t;
    o->relative_m = height(p, o->reference_pa);
    if (o->pressure_count < 3) return false;
    int32_t median = filtered_pressure(o);
    double h = median == p ? o->relative_m : height(median, o->reference_pa);
    bool motion=o->motion.valid && o->motion.time_ms<=t && t-o->motion.time_ms<=100 &&
        isfinite(o->motion.axial_force) && isfinite(o->motion.nose_down) &&
        isfinite(o->motion.rate_norm) && o->motion.rate_norm>=0.0f;
    for (unsigned i=0;i<3;i++) motion=motion && isfinite(o->motion.velocity[i]) && isfinite(o->motion.acceleration[i]);
    bool fix=recent(gnss,GNSS,t,1000) && gnss_fix_3d(gnss->pvt);
    float gnss_h=fix ? (float)(int32_t)read_u32le(gnss->pvt+36)*0.001f : 0.0f;
    float gnss_vd=fix ? (float)(int32_t)read_u32le(gnss->pvt+56)*0.001f : 0.0f;
    if (o->phase==ON_PAD && fix && !o->have_pad_gnss) {
        o->pad_gnss_m=o->gnss_peak_m=gnss_h; o->have_pad_gnss=true;
    }
    if (fix && gnss_h>o->gnss_peak_m) o->gnss_peak_m=gnss_h;
    uint64_t elapsed=t-o->trend_ms;
    if (!o->trends_valid || !elapsed || elapsed>250) {
        o->smooth_vd=o->motion.velocity[2]; o->smooth_ad=o->motion.acceleration[2];
        o->smooth_axial=o->motion.axial_force; o->smooth_baro=(float)h; o->baro_rate=0.0f;
        o->candidate=false;
    } else {
        float dt=(float)elapsed*0.001f, a=dt/(0.15f+dt), old=o->smooth_baro;
        o->smooth_baro+=a*((float)h-o->smooth_baro);
        o->baro_rate+=a*((o->smooth_baro-old)/dt-o->baro_rate);
        o->smooth_vd+=a*(o->motion.velocity[2]-o->smooth_vd);
        o->smooth_ad+=a*(o->motion.acceleration[2]-o->smooth_ad);
        o->smooth_axial+=a*(o->motion.axial_force-o->smooth_axial);
    }
    o->trend_ms=t; o->trends_valid=motion;
    Phase before = o->phase;
    switch (before) {
    case ON_PAD:
        if (held(o,motion && o->motion.launch_seen && fix && o->have_pad_gnss &&
                 gnss_h>o->pad_gnss_m+2.0f && gnss_vd< -1.0f && h>3.0 &&
                 o->smooth_vd< -3.0f && o->motion.nose_down< -0.25f,t,40)) {
            o->phase = BOOST;
            o->peak_m = h;
            o->peak_speed=-o->smooth_vd;
        }
        break;
    case BOOST:
        if (h>o->peak_m) o->peak_m=h;
        if (-o->smooth_vd>o->peak_speed) o->peak_speed=-o->smooth_vd;
        if (held(o,motion && o->smooth_axial<9.80665f && o->smooth_ad>1.0f &&
                 o->smooth_vd< -3.0f && -o->smooth_vd<o->peak_speed-1.0f,t,150)) o->phase=COAST;
        break;
    case COAST:
    case ASCENT:
        if (h > o->peak_m) {
            o->peak_m = h;
        }
        /* Vertical velocity, not total speed: horizontal motion at apogee is normal.
         * Attitude/gyro checks reject implausible evidence without requiring nose-down. */
        if (held(o,motion && fix && o->smooth_vd>0.5f && o->smooth_ad> -2.0f &&
                 o->baro_rate<0.5f && h<o->peak_m-1.0 && gnss_vd>0.0f &&
                 gnss_h<=o->gnss_peak_m-0.5f && isfinite(o->motion.nose_down) &&
                 isfinite(o->motion.rate_norm) && o->motion.rate_norm<20.0f,t,200)) {
            o->phase = DESCENT;
            o->landing_window = false;
        }
        break;
    case DESCENT:
        if (landed(o, t, h, imu, gnss)) {
            o->phase = LANDED;
        }
        break;
    default:
        break;
    }
    if (before != o->phase) {
        o->votes = 0;
        o->candidate=false;
    }
    return before != o->phase;
}
