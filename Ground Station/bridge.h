#pragma once
#include "serial.h"
uint32_t bridge_rx_frames(void);
void bridge_frame(Port source, const char *payload);
bool queue_frame(Port destination, const char *payload);
void discard_queued_frames(Port destination);
