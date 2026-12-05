#pragma once
#include <stdint.h>

/* Call under the runtime's critical section at least once per 32-bit tick period. */
typedef struct {
    uint32_t last;
    uint64_t epoch;
} BootClock;
static inline uint64_t boot_clock_read(BootClock *clock, uint32_t timer) {
    if (timer < clock->last) {
        clock->epoch += UINT64_C(1) << 32;
    }
    clock->last = timer;
    return clock->epoch + timer;
}
