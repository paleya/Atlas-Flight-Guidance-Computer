#pragma once
#include "record.h"
/* Keep NAV-PVT and recognize the ACK/NAK for our RAM-only CFG-VALSET. */
typedef struct {
    uint8_t state, cls, id, a, b, received_a, data[PVT_BYTES];
    uint16_t length, index;
    uint32_t bad;
    int8_t config_ack; /* +1 ACK, -1 NAK on this byte; otherwise zero. */
} UbxReader;
bool ubx_read(UbxReader *u, uint8_t byte);
enum { UBX_CONFIG_CAPACITY = 160 };
size_t ubx_enable_pvt(uint8_t out[UBX_CONFIG_CAPACITY]);
