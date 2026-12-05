#pragma once
#include <stdbool.h>
#include <math.h>

/* Conservative pressure-port quarantine, NOT a calibrated Mach measurement.
 * These ground-speed thresholds leave margin below the original 260 m/s onset;
 * airspeed, wind, port placement and vent lag still require airframe validation.
 * Requalify only after continuous low-speed observations, not one slow sample. */
#define BARO_BLOCK_SPEED_M_S 220.0f
#define BARO_CLEAR_SPEED_M_S 180.0f
#define BARO_CLEAR_DWELL_S 1.0f
#define BARO_GUARD_MAX_DT_S 0.25f
typedef struct { bool blocked; float clear_s; } BaroGuard;

/* Zero dt may block/reset qualification but never contributes recovery time.
 * A zero-initialized guard allows pad measurements before first high-speed use. */
static inline bool baro_guard_step(BaroGuard *g, float speed_m_s, float dt_s) {
    if (!g) return false;
    if (!isfinite(speed_m_s) || speed_m_s<0.0f || !isfinite(dt_s) ||
        dt_s<0.0f || dt_s>BARO_GUARD_MAX_DT_S || speed_m_s>=BARO_BLOCK_SPEED_M_S) {
        g->blocked=true; g->clear_s=0.0f;
    } else if (g->blocked) {
        if (speed_m_s>BARO_CLEAR_SPEED_M_S) g->clear_s=0.0f;
        else {
            g->clear_s=fminf(g->clear_s+dt_s,BARO_CLEAR_DWELL_S);
            if (g->clear_s>=BARO_CLEAR_DWELL_S) { g->blocked=false; g->clear_s=0.0f; }
        }
    } else g->clear_s=0.0f;
    return !g->blocked;
}

/* A corrected historical trajectory cannot undo a real-time quarantine.
 * Keep the slower of two pending requalification windows at replay commit. */
static inline void baro_guard_preserve(BaroGuard *candidate, const BaroGuard *live) {
    if (!live->blocked) return;
    if (candidate->blocked) candidate->clear_s=fminf(candidate->clear_s,live->clear_s);
    else *candidate=*live;
}
