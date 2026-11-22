#pragma once
#include "navigation.h"

/* Single-core priority contract: live prediction/local updates have one HIGHER
 * priority owner; this worker has one lower-priority owner. lock/unlock exclude
 * task switches during snapshots/commit, never during Kalman arithmetic.
 * Increment generation when resetting navigation, including before alignment.
 * Do not use synchronous nav_gnss_begin/nav_replay_advance with this worker. */
typedef struct {
    Navigation *navigation;
    const volatile uint32_t *generation;
    void (*lock)(void);
    void (*unlock)(void);
} NavShared;
typedef struct {
    Eskf filter;
    NavSlot input;
    NavEstimate corrected[NAV_HISTORY];
    uint32_t generation, tick, start_tick;
    unsigned cursor, start;
    bool active;
} NavReplayWorker;
EskfResult nav_async_begin(const NavShared *shared, NavReplayWorker *worker, uint32_t generation, uint32_t epoch_us,
                          const float p[3], const float v[3], const float variance[6]);
EskfResult nav_async_advance(const NavShared *shared, NavReplayWorker *worker, unsigned budget);
