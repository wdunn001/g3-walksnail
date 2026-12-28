/*
 * avatar_ldpc.h: the Walksnail Avatar's LDPC code, through the decoder for the plain one.
 *
 * It is IEEE 802.16e rate 1/2 (n = 2304, z = 96), but the 96 checks of block row 5 (counted from 0) come out odd. A fixed word with
 * just these checks odd turns one code into the other. With data 0 there is one such word: every parity bit 1. (Block row 5 has three
 * parity columns, 12, 17 and 18; every other one has two.) So a word of this code is a plain one with its parity half inverted: the
 * parity half's soft values change sign on the way in, and the data bits come out right as they are.
 *
 * On the DSP that is words_kernel.py's copy of the columns with its two variants the other way round, dsp/ceva/avatar_ldpc.py.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_LDPC_H
#define AVATAR_LDPC_H

#include "ar8030_phy.h"

#include <string.h>

/* The inverted block row, and the block columns that are turned over: a bit each */
#define AVATAR_LDPC_INVERTED_ROW 5
#define AVATAR_LDPC_FLIPPED_COLS 0xfff000u

static inline void avatar_ldpc_flip_soft(int16_t llr[AR8030_LDPC_N]) {
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        if (AVATAR_LDPC_FLIPPED_COLS >> i / AR8030_LDPC_Z & 1u) llr[i] = llr[i] == INT16_MIN ? INT16_MAX : (int16_t)-llr[i];
    }
}

static inline void avatar_ldpc_flip_bits(uint8_t bits[AR8030_LDPC_N]) {
    for (int i = 0; i < AR8030_LDPC_N; i++) bits[i] ^= AVATAR_LDPC_FLIPPED_COLS >> i / AR8030_LDPC_Z & 1u;
}

/* ar8030_ldpc_decode_word() for this code: how many checks still fail. Data bits first, as they were sent. */
static inline int avatar_ldpc_decode_word(const int16_t llr[AR8030_LDPC_N], int max_iters, uint8_t bits[AR8030_LDPC_N], int *flips) {
    int16_t plain[AR8030_LDPC_N];
    memcpy(plain, llr, sizeof plain);
    avatar_ldpc_flip_soft(plain);
    const int failing = ar8030_ldpc_decode_word(plain, NULL, max_iters, bits, flips);
    avatar_ldpc_flip_bits(bits);
    return failing;
}

#endif
