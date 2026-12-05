#include "rail_check.h"

void check_rails(RailWindow *window, const Record *rails, Record *result) {
    /* RAILS values 1..4 are the 3.3 V, 8.4 V, 5 V and protected input channels. */
    static const int limits_mv[][2] = {{3200, 3400}, {8300, 8500}, {4900, 5100}, {14000, 17000}};
    *result = (Record){.kind = RAIL_CHECK};
    uint64_t now = rails->uptime_ms;
    if (window->started && now <= window->last_ms) return;
    if (window->started && now - window->last_ms > 500) *window = (RailWindow){0};
    window->started = true;
    window->last_ms = now;
    for (unsigned i = 0; i < 4; i++) {
        int mv = rails->value[i + 1];
        RailState state = RAIL_IN_RANGE;
        if (mv < 0) state = RAIL_UNKNOWN;
        else if (mv < limits_mv[i][0]) state = RAIL_LOW;
        else if (mv > limits_mv[i][1]) state = RAIL_HIGH;
        if (state != window->candidate[i]) {
            window->candidate[i] = state;
            window->count[i] = 0;
        }
        if (window->count[i] < 3) window->count[i]++;
        result->value[i] = window->count[i] == 3 ? state : RAIL_UNKNOWN;
    }
}
