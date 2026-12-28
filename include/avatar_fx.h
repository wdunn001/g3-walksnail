/*
 * avatar_fx.h: the fixed-point operations of the Avatar receiver, as the CEVA-XC DSP does them, so that a kernel can be compared to the bit.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_FX_H
#define AVATAR_FX_H

#include <stdint.h>

#include "avatar_tables.h"

typedef struct { int16_t i, q; } avatar_ci16;
typedef struct { int32_t i, q; } avatar_ci32;

/* A turn is an angle: 2^32 is the full circle */
typedef uint32_t avatar_turn;

/* Sums of 16 bits wrap (vadd16, vaddsub16) */
static inline int16_t avatar_wrap(int32_t v) { return (int16_t)(uint16_t)(uint32_t)v; }
/* vmin16 with vmax16 */
static inline int16_t avatar_clip(int32_t v, int32_t most) { return (int16_t)(v > most ? most : v < -most ? -most : v); }

/* vmpyxp{8op,conj} with a shift of 15: a conj(b), rounded down. Wraps only if both are full scale. */
static inline avatar_ci16 avatar_mulc(avatar_ci16 a, avatar_ci16 b) {
    return (avatar_ci16){ avatar_wrap((int32_t)(((int64_t)a.i * b.i + (int64_t)a.q * b.q) >> 15)), avatar_wrap((int32_t)(((int64_t)a.q * b.i - (int64_t)a.i * b.q) >> 15)) };
}
/* The one without conj */
static inline avatar_ci16 avatar_mul(avatar_ci16 a, avatar_ci16 b) {
    return (avatar_ci16){ avatar_wrap((int32_t)(((int64_t)a.i * b.i - (int64_t)a.q * b.q) >> 15)), avatar_wrap((int32_t)(((int64_t)a.i * b.q + (int64_t)a.q * b.i) >> 15)) };
}

/* 32767 e^(j angle), from the table by a line between two of its points */
static inline avatar_ci16 avatar_unit(avatar_turn a) {
    const int16_t *p = avatar_circle[a >> 22], *n = avatar_circle[(a >> 22) + 1u];
    const int32_t f = (int32_t)(a >> 7 & 0x7fffu);
    return (avatar_ci16){ (int16_t)(p[0] + (((n[0] - p[0]) * f + 0x4000) >> 15)), (int16_t)(p[1] + (((n[1] - p[1]) * f + 0x4000) >> 15)) };
}

avatar_turn avatar_angle(int64_t i, int64_t q);  /* of i + j q, by CORDIC, within 2^-24 of a circle; 0 of 0 */
int      avatar_log2(uint64_t v);                /* the highest bit set, -1 of 0 */

/* Turns for the places 0..count - 1 of a row, e^(j (start + step n)): table entry n is coarse[n / 64] times fine[n % 64]. A DSP gets the two short tables. */
typedef struct { avatar_ci16 fine[64], coarse[32]; } avatar_turns;
void avatar_turns_make(avatar_turns *t, avatar_turn start, avatar_turn step, int count);
static inline avatar_ci16 avatar_turns_at(const avatar_turns *t, int n) { return avatar_mul(t->fine[n % 64], t->coarse[n / 64]); }

/* The transform of dsp/ceva/sdk/dsp_kernels.py with the first stage halving too (emit_fourstep_fft_body with s1[1] set): n = 1024 gives 1/128 of the sum,
 * 2048 gives 1/256. The same to the bit (test/avatar_fft_dsp.py). |in| below 16384 or the first stage wraps. */
void avatar_fft(const avatar_ci16 *in, avatar_ci16 *out, int n);

#endif
