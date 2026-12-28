/*
 * avatar_fft.c: the transform of our DSP's kernels in C, and the angle arithmetic (avatar_fx.h).
 *
 * n = R x C: R-point transforms down the columns, a turn by W^(r c), C-point ones along the rows. Each is two stages of radix 4, the first without turns,
 * and one or two of radix 2.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_fx.h"

#include <math.h>
#include <string.h>

typedef avatar_ci16 c16;

static c16 add(c16 a, c16 b) { return (c16){ avatar_wrap(a.i + b.i), avatar_wrap(a.q + b.q) }; }
static c16 sub(c16 a, c16 b) { return (c16){ avatar_wrap(a.i - b.i), avatar_wrap(a.q - b.q) }; }
static c16 half(c16 a) { return (c16){ (int16_t)(a.i >> 1), (int16_t)(a.q >> 1) }; }
static c16 minus_j(c16 a, c16 b) { return (c16){ avatar_wrap(a.i + b.q), avatar_wrap(a.q - b.i) }; } /* vswasw's two */
static c16 plus_j(c16 a, c16 b) { return (c16){ avatar_wrap(a.i - b.q), avatar_wrap(a.q + b.i) }; }

/* e^(j 2 pi k / 2048) as the kernels' tables have it: `one` 32767, or 16384 where a turn halves too. Taken in the circle's first eighth, so that every machine
 * rounds alike: none of the 257 values is near a half. */
static c16 twiddle(int k, int one) {
    static int16_t cs[2][257][2];
    static int made;
    if (!made) {
        for (int n = 0; n <= 256; n++) {
            for (int h = 0; h < 2; h++) {
                const double by = h ? 16384.0 : 32767.0, a = 6.283185307179586477 * n / 2048.0;
                cs[h][n][0] = (int16_t)floor(by * cos(a) + 0.5), cs[h][n][1] = (int16_t)floor(by * sin(a) + 0.5);
            }
        }
        made = 1;
    }
    k &= 2047;
    const int quarter = k / 512, in = k % 512, h = one == 16384;
    const int16_t c = in <= 256 ? cs[h][in][0] : cs[h][512 - in][1], s = in <= 256 ? cs[h][in][1] : cs[h][512 - in][0];
    switch (quarter) {
    case 0: return (c16){ c, s };
    case 1: return (c16){ (int16_t)-s, c };
    case 2: return (c16){ (int16_t)-c, (int16_t)-s };
    default: return (c16){ s, (int16_t)-c };
    }
}

static int reversed(int v, int bits) {
    int r = 0;
    for (int b = 0; b < bits; b++) r |= (v >> b & 1) << (bits - 1 - b);
    return r;
}

/* An n-point transform (16, 32 or 64) of x[0], x[stride], ...: halves in the first stages of radix 4, in the second once or (`quarter`) twice, and in each of
 * radix 2 */
static void column(const c16 *x, int stride, c16 *y, int n, int quarter) {
    const int bits = avatar_log2((uint64_t)n);
    for (int g = 0; g < n; g += 4) {
        c16 v[4];
        for (int k = 0; k < 4; k++) v[k] = x[reversed(g + k, bits) * stride];
        const c16 a = half(add(v[0], v[1])), b = half(sub(v[0], v[1])), c = half(add(v[2], v[3])), d = half(sub(v[2], v[3]));
        y[g] = add(a, c), y[g + 2] = sub(a, c), y[g + 1] = minus_j(b, d), y[g + 3] = plus_j(b, d);
    }
    for (int g = 0; g < n; g += 16) {
        for (int k = 0; k < 4; k++) {
            c16 *p = y + g + k;
            const c16 p0 = half(p[0]), p1 = avatar_mulc(p[4], twiddle(2 * k * 128, 16384)), p2 = avatar_mulc(p[8], twiddle(k * 128, 16384)),
                      p3 = avatar_mulc(p[12], twiddle(3 * k * 128, 16384));
            c16 a = add(p0, p1), b = sub(p0, p1), c = add(p2, p3), d = sub(p2, p3);
            if (quarter) a = half(a), b = half(b), c = half(c), d = half(d);
            p[0] = add(a, c), p[8] = sub(a, c), p[4] = minus_j(b, d), p[12] = plus_j(b, d);
        }
    }
    for (int h = 16; h < n; h *= 2) {
        for (int g = 0; g < n; g += 2 * h) {
            for (int k = 0; k < h; k++) {
                const c16 a = half(y[g + k]), b = avatar_mulc(y[g + k + h], twiddle(k * (1024 / h), 16384));
                y[g + k] = add(a, b), y[g + k + h] = sub(a, b);
            }
        }
    }
}

void avatar_fft(const avatar_ci16 *in, avatar_ci16 *out, int n) {
    enum { C = 32 };
    const int rows = n / C;
    c16 mid[2048], y[64];
    for (int c = 0; c < C; c++) {
        column(in + c, C, y, rows, 0);
        for (int r = 0; r < rows; r++) mid[r * C + c] = avatar_mulc(y[r], twiddle(r * c * (2048 / n), 32767));
    }
    for (int r = 0; r < rows; r++) {
        column(mid + r * C, 1, y, C, 1);
        for (int c = 0; c < C; c++) out[c * rows + r] = y[c];
    }
}

int avatar_log2(uint64_t v) {
    int n = -1;
    for (; v; v >>= 1) n++;
    return n;
}

avatar_turn avatar_angle(int64_t i, int64_t q) {
    /* atan(2^-k) in turns */
    static const uint32_t k_atan[24] = {
        536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245, 2670163, 1335087, 667544, 333772, 166886, 83443,
        41722, 20861, 10430, 5215, 2608, 1304, 652, 326, 163, 81,
    };
    if (!i && !q) return 0;
    const uint64_t ai = (uint64_t)(i < 0 ? -i : i), aq = (uint64_t)(q < 0 ? -q : q);
    const int up = 60 - avatar_log2(ai > aq ? ai : aq); /* to full use of 64 bits, with room for the growth of 1.65 */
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

void avatar_turns_make(avatar_turns *t, avatar_turn start, avatar_turn step, int count) {
    for (int k = 0; k < 64; k++) t->fine[k] = avatar_unit(step * (uint32_t)k);
    for (int k = 0; k < 32; k++) t->coarse[k] = k * 64 < count ? avatar_unit(start + step * (uint32_t)(k * 64)) : (avatar_ci16){ 0, 0 };
}
