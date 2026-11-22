#include "frame.h"
#include <stdio.h>
#include <string.h>

uint16_t frame_crc(const char *data, size_t n) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(uint8_t)data[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
        }
    }
    return crc;
}
size_t frame_encode(const char *payload, char *line, size_t cap) {
    size_t n = strlen(payload);
    if (!n || n + 8 > cap || strpbrk(payload, "@*\r\n")) {
        return 0;
    }
    int count = snprintf(line, cap, "@%s*%04X\n", payload, (unsigned)frame_crc(payload, n));
    return count > 0 ? (size_t)count : 0;
}
static int nibble(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}
const char *frame_read(FrameReader *r, uint8_t b) {
    if (b == '@') {
        if (r->collecting) {
            r->errors++;
        }
        r->collecting = true;
        r->used = 0;
        return NULL;
    }
    if (!r->collecting) {
        return NULL;
    }
    if (b == '\n') {
        r->collecting = false;
        if (r->used && r->bytes[r->used - 1] == '\r') {
            r->used--;
        }
        if (r->used >= 6 && r->bytes[r->used - 5] == '*') {
            size_t n = r->used - 5;
            uint16_t expected = 0;
            for (size_t i = n + 1; i < r->used; i++) {
                int digit = nibble(r->bytes[i]);
                if (digit < 0) {
                    r->errors++;
                    return NULL;
                }
                expected = (uint16_t)(16 * expected + digit);
            }
            if (expected == frame_crc(r->bytes, n)) {
                r->bytes[n] = '\0';
                return r->bytes;
            }
        }
        r->errors++;
    } else if ((b >= 32 && b <= 126) || b == '\r') {
        if (r->used < sizeof r->bytes - 1) {
            r->bytes[r->used++] = (char)b;
        } else {
            r->collecting = false;
            r->errors++;
        }
    } else {
        r->collecting = false;
        r->errors++;
    }
    return NULL;
}
