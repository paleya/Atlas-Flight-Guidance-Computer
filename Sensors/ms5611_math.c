#include "ms5611_math.h"
bool ms_prom_valid(const uint16_t c[8]) {
    bool all_zero = true, all_ones = true;
    uint16_t remainder = 0;
    for (unsigned i = 1; i <= 6; i++) {
        all_zero &= c[i] == 0;
        all_ones &= c[i] == 0xffff;
    }
    for (unsigned i = 0; i < 16; i++) {
        uint16_t word = c[i / 2];
        if (i == 15) {
            word &= 0xff00;
        }
        remainder ^= (i & 1) ? (word & 0xff) : (word >> 8);
        for (unsigned bit = 0; bit < 8; bit++) {
            remainder =
                (uint16_t)((remainder & 0x8000) ? (remainder << 1) ^ 0x3000 : remainder << 1);
        }
    }
    return !all_zero && !all_ones && (c[7] & 15) == (remainder >> 12);
}
bool ms_compensate(const uint16_t c[8], uint32_t d1, uint32_t d2, int32_t *pa, int32_t *centi_c) {
    if (!d1 || !d2 || d1 >= 0xffffff || d2 >= 0xffffff) {
        return false;
    }
    int64_t dt = (int64_t)d2 - ((int64_t)c[5] << 8);
    int64_t temp = 2000 + (dt * c[6] >> 23);
    int64_t off = ((int64_t)c[2] << 16) + (c[4] * dt >> 7);
    int64_t sens = ((int64_t)c[1] << 15) + (c[3] * dt >> 8);
    if (temp < 2000) {
        int64_t cold = (temp - 2000) * (temp - 2000);
        off -= 5 * cold / 2;
        sens -= 5 * cold / 4;
        if (temp < -1500) {
            cold = (temp + 1500) * (temp + 1500);
            off -= 7 * cold;
            sens -= 11 * cold / 2;
        }
        temp -= dt * dt >> 31;
    }
    int64_t pressure = (((int64_t)d1 * sens >> 21) - off) >> 15;
    *pa = (int32_t)pressure;
    *centi_c = (int32_t)temp;
    return true;
}
