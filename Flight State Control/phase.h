#pragma once
#include "record.h"
#include "../Helpers/baro_guard.h"
typedef struct {
    uint64_t time_ms, launch_ms;
    float velocity[3], acceleration[3], axial_force, rate_norm, nose_down;
    bool valid, launch_seen;
} FlightMotion;
typedef struct { uint64_t start_ms,last_ms,launch_ms; bool pending,seen; } LaunchWindow;
void launch_sample(LaunchWindow *window, FlightMotion *motion, bool on_pad);
/* One hold timer: "has this evidence been true without a break, and since when".
 * Each apogee case in COAST owns one, so a case that is false cannot restart another's. */
typedef struct { bool running; uint64_t since; } Hold;
enum { APOGEE_HOLDS = 4 }; /* Raise this when a case is added. */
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
    BaroGuard baro_guard;
    bool pressure_trusted, filtered_valid, baro_trends_valid, pressure_peak_incomplete;
    bool pressure_recovery_pending, have_pressure_height;
    float last_pressure_height, pad_baro_m, pad_gnss_accuracy;
    uint64_t pressure_height_ms, baro_trend_ms;
    bool nav_seen, tilt_over, tilt_candidate, seen_upward;
    uint32_t nav_tow;
    uint64_t nav_epoch_ms, descent_first_ms, tilt_since_ms;
    unsigned descent_epochs;
    float nav_height, nav_vd, nav_accuracy, nav_speed_accuracy, gnss_peak_lower_m;
    float descent_first_height, descent_first_accuracy;
    Hold apogee_hold[APOGEE_HOLDS]; /* held_on() timers; cleared on every stage change. */
} Observer;
void observer_init(Observer *o);
bool observer_pad(Observer *o);
bool observer_zero(Observer *o, int32_t reference_pa);
bool observer_sample(Observer *o, uint64_t time_ms, int32_t pressure_pa,
                     const Record *imu, const Record *gnss);
bool observer_recover(Observer *o);
void apogee_report(Record *report, double peak_m, uint64_t now, const Record *gnss);
