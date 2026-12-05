#pragma once
#include <stdbool.h>

/* Called by the task that owns USB, after receiving the local update frame. */
void dfu_request(void);
/* Called from Reset_Handler before C runtime initialization. */
bool dfu_take_request(void);
