#pragma once
#include "record.h"

/* One pass over the serial queues, scheduled by the radio task in either role. */
void link_poll(uint32_t now_ms);
void transport_health(Record *out);
