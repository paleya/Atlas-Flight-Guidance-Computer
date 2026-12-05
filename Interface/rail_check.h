#pragma once
#include "record.h"

typedef enum { RAIL_UNKNOWN, RAIL_LOW, RAIL_IN_RANGE, RAIL_HIGH } RailState;
typedef struct {
    RailState candidate[4];
    unsigned count[4];
    uint64_t last_ms;
    bool started;
} RailWindow;
void check_rails(RailWindow *window, const Record *rails, Record *result);
