/*
 * avatar_angle.h: the angle arithmetic of the Avatar receiver, for the receiver (avatar_fft.c) and for the radio's M7, which has no library to link with.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_ANGLE_H
#define AVATAR_ANGLE_H

#include "avatar_fx.h"

static inline int avatar_log2_of(uint64_t v) {
    int n = -1;
    for (; v; v >>= 1) n++;
    return n;
}

static inline avatar_turn avatar_angle_of(int64_t i, int64_t q) {
    /* atan(2^-k) in turns */
    static const uint32_t k_atan[24] = {
        536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245, 2670163, 1335087, 667544, 333772, 166886, 83443,
        41722, 20861, 10430, 5215, 2608, 1304, 652, 326, 163, 81,
    };
    if (!i && !q) return 0;
    const uint64_t ai = (uint64_t)(i < 0 ? -i : i), aq = (uint64_t)(q < 0 ? -q : q);
    const int up = 60 - avatar_log2_of(ai > aq ? ai : aq); /* to full use of 64 bits, with room for the growth of 1.65 */
    int64_t x = up >= 0 ? i * ((int64_t)1 << up) : i >> -up, y = up >= 0 ? q * ((int64_t)1 << up) : q >> -up;
    avatar_turn a = 0;
    if (x < 0) x = -x, y = -y, a = 0x80000000u;
    for (int k = 0; k < 24; k++) {
        const int64_t dx = y >> k, dy = x >> k;
        if (y > 0) x += dx, y -= dy, a += k_atan[k];
        else x -= dx, y += dy, a -= k_atan[k];
    }
    return a;
}

static inline void avatar_turns_of(avatar_turns *t, avatar_turn start, avatar_turn step, int count) {
    for (int k = 0; k < 64; k++) t->fine[k] = avatar_unit(step * (uint32_t)k);
    for (int k = 0; k < 32; k++) t->coarse[k] = k * 64 < count ? avatar_unit(start + step * (uint32_t)(k * 64)) : (avatar_ci16){ 0, 0 };
}

#endif
