#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { CONT_UNKNOWN, CONT_OPEN, CONT_CLOSED };
typedef struct { uint32_t last_ms; uint8_t candidate[5],count[5],state[5],supply_count; bool supply_present,started; } Continuity;
/* Values are calibrated equivalent armed-bus/drain millivolts. The fitted J5
 * has no separate digital contact: supply voltage is the arm-link proxy. */
void continuity_update(Continuity *c,uint32_t now_ms,int32_t supply_mv,const int32_t drain_mv[5],bool quiet);
