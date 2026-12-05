#include "radio_status.h"
#include <string.h>
static uint16_t accumulate(uint16_t crc, uint8_t b) {
    uint8_t t = (uint8_t)(b ^ (crc & 255));
    t ^= (uint8_t)(t << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}
bool modem_byte(ModemStatusReader *r, uint8_t b, bool *ready, int32_t fields[7]) {
    *ready = false;
    if (!r->used && b != 0xfe && b != 0xfd) {
        return false;
    }
    uint8_t *p = r->packet;
    p[r->used++] = b;
    bool v2 = p[0] == 0xfd;
    if (r->used == 2) {
        /* An ASCII frame can follow a truncated modem prefix. Pass its start
         * byte to the transparent parser when it cannot be a modem length. */
        if (!p[1] || p[1] > 9 || (!v2 && p[1] != 9)) {
            r->used = 0;
            return b != '@';
        }
        r->total = p[1] + (v2 ? 12u : 8u);
    }
    if (v2 && r->used == 3 && (p[2] & 1)) {
        r->total += 13;
    }
    if (r->used < 2 || r->used < r->total) {
        return true;
    }
    r->used = 0;
    unsigned h = v2 ? 10 : 6, len = p[1];
    if (!len || len > 9 ||
        (v2 ? (p[2] != 0 || p[7] != 109 || p[8] || p[9]) : (p[5] != 109 || len != 9))) {
        return true;
    }
    uint16_t crc = 0xffff;
    for (unsigned i = 1; i < h + len; i++) {
        crc = accumulate(crc, p[i]);
    }
    if (accumulate(crc, 185) != read_u16le(p + h + len)) {
        return true;
    }
    uint8_t payload[9] = {0};
    memcpy(payload, p + h, len);
    for (unsigned i = 0; i < 5; i++) {
        fields[i] = payload[4 + i];
    }
    fields[5] = read_u16le(payload);
    fields[6] = read_u16le(payload + 2);
    *ready = true;
    return true;
}
