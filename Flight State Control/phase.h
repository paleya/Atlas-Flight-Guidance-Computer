#pragma once
#include "record.h"
typedef struct {
    uint64_t time_ms, launch_ms;
    float velocity[3], acceleration[3], axial_force, rate_norm, nose_down;
    bool valid, launch_seen;
} FlightMotion;
typedef struct { uint64_t start_ms,last_ms,launch_ms; bool pending,seen; } LaunchWindow;
void launch_sample(LaunchWindow *window, FlightMotion *motion, bool on_pad);
/* Multisensor state machine. Apogee is emitted on entry to descent. */
typedef struct {
    Phase phase;
    double reference_pa, peak_m, window_low, window_high;
    uint64_t last_ms, since_ms;
    unsigned votes;
    bool have_sample, explicit_reference, landing_window, have_epoch;
    int32_t pressures[3], landing_lat, landing_lon, landing_msl;
    unsigned pressure_count, pressure_index;
    uint32_t fix_tow;
    uint64_t epoch_ms;
    double relative_m;
    FlightMotion motion;
    float smooth_vd, smooth_ad, smooth_axial, smooth_baro, baro_rate;
    float peak_speed, gnss_peak_m, pad_gnss_m;
    uint64_t candidate_since, trend_ms;
    bool candidate, trends_valid, have_pad_gnss;
} Observer;
void observer_init(Observer *o);
bool observer_pad(Observer *o);
bool observer_zero(Observer *o, int32_t reference_pa);
bool observer_sample(Observer *o, uint64_t time_ms, int32_t pressure_pa,
                     const Record *imu, const Record *gnss);
bool observer_recover(Observer *o);
void apogee_report(Record *report, double peak_m, uint64_t now, const Record *gnss);
