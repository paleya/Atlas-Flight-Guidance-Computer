#include "ubx.h"
#include <string.h>
static void sum(UbxReader *u, uint8_t b) {
    u->a += b;
    u->b += u->a;
}
bool ubx_read(UbxReader *u, uint8_t b) {
    u->config_ack = 0;
    switch (u->state) {
    case 0:
        if (b == 0xb5) {
            u->state = 1;
        }
        break;
    case 1:
        u->state = b == 0x62 ? 2 : (b == 0xb5 ? 1 : 0);
        break;
    case 2:
        u->a = u->b = 0;
        u->cls = b;
        sum(u, b);
        u->state++;
        break;
    case 3:
        u->id = b;
        sum(u, b);
        u->state++;
        break;
    case 4:
        u->length = b;
        sum(u, b);
        u->state++;
        break;
    case 5:
        u->length |= (uint16_t)b << 8;
        sum(u, b);
        u->index = 0;
        u->state = u->length ? 6 : 7;
        if (u->length > 2048) {
            u->bad++;
            u->state = 0;
        }
        break;
    case 6:
        if (u->index < PVT_BYTES) {
            u->data[u->index] = b;
        }
        sum(u, b);
        if (++u->index == u->length) {
            u->state = 7;
        }
        break;
    case 7:
        u->received_a = b;
        u->state++;
        break;
    case 8:
        u->state = 0;
        if (u->a != u->received_a || u->b != b) {
            u->bad++;
            if (b == 0xb5) {
                u->state = 1;
            }
            break;
        }
        if (u->cls == 5 && u->id <= 1 && u->length == 2 &&
            u->data[0] == 6 && u->data[1] == 0x8a)
            u->config_ack = u->id == 1 ? 1 : -1;
        return u->cls == 1 && u->id == 7 && u->length == PVT_BYTES;
    }
    return false;
}
size_t ubx_enable_pvt(uint8_t out[UBX_CONFIG_CAPACITY]) {
    /* CFG-VALSET, RAM only. 10 Hz NAV-PVT and a rising GPS-aligned 1 PPS.
     * Disable NMEA to leave room on the existing 38400-baud UART. */
    static const struct { uint32_t key, value; unsigned bytes; } settings[]={
        /* M9 SPG 4.04: AIR4. The default portable model limits vertical speed. */
        {0x20110021u,8,1},
        {0x10740001u,1,1}, {0x10740002u,0,1}, {0x20910007u,1,1},
        {0x30210001u,100,2}, {0x30210002u,1,2}, {0x20210003u,1,1},
        {0x20050023u,0,1}, {0x20050030u,1,1}, /* period and pulse-length mode */
        {0x40050002u,1000000,4}, {0x40050003u,1000000,4},
        {0x40050004u,100000,4}, {0x40050005u,100000,4},
        {0x10050007u,1,1}, {0x10050008u,1,1}, {0x10050009u,1,1},
        {0x1005000au,1,1}, {0x1005000bu,1,1}, {0x2005000cu,1,1}
    };
    const uint8_t header[]={0xb5,0x62,0x06,0x8a,0,0,0,1,0,0};
    memcpy(out,header,sizeof header);
    size_t n=sizeof header;
    for (unsigned i=0; i<sizeof settings/sizeof *settings; i++) {
        for (unsigned j=0; j<4; j++) out[n++]=(uint8_t)(settings[i].key>>(8*j));
        for (unsigned j=0; j<settings[i].bytes; j++) out[n++]=(uint8_t)(settings[i].value>>(8*j));
    }
    out[4]=(uint8_t)(n-6); out[5]=(uint8_t)((n-6)>>8);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < n; i++) {
        a += out[i];
        b += a;
    }
    out[n++] = a;
    out[n++] = b;
    return n;
}
