#include "bridge.h"
#include "commands.h"
#include "storage.h"
#include <string.h>
static uint32_t received;
uint32_t bridge_rx_frames(void) {
    return received;
}
void bridge_frame(Port source, const char *payload) {
    if (source == PORT_USB) {
        Command c;
        if (command_parse(payload, &c)) {
            if (c.action == CMD_PYRO_DISARM || c.action == CMD_HIL_STOP)
                discard_queued_frames(PORT_RADIO);
            queue_frame(PORT_RADIO, payload);
        }
    } else if (!strncmp(payload, "D1,", 3)) {
        received++;
        ground_log_row(payload + 3);
        queue_frame(PORT_USB, payload);
    } else if (!strncmp(payload, "A1,", 3)) {
        queue_frame(PORT_USB, payload);
    }
}
