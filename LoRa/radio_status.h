#pragma once
#include "record.h"
typedef struct {
    uint8_t packet[280];
    unsigned used, total;
} ModemStatusReader;
/* Recognizes modem-injected MAVLink RADIO_STATUS alongside the transparent stream. */
bool modem_byte(ModemStatusReader *reader, uint8_t byte, bool *ready, int32_t fields[7]);
