/*
 * avatar_front.h: the tables with which the radio's DSP does stages 3 to 7 of the reference receiver (avatar_rx.h), bit for bit: dsp/ceva/avatar_front.py.
 * docs/avatar/DSP.md has the formats, the memory and the times. The receiver itself is avatar_rx.c, there is no other one here.
 *
 * On the DSP a symbol's row has the carriers K = -864..895 in ascending order, the empty one in the middle too: so everything that repeats with K does so along
 * the whole row. Those above 864 only fill the vectors.
 *
 * One sequence is enough. Pilots (docs/avatar/PROTOCOL.md, 4.2) and carrier signs (5) come from two registers, but P taken at every ninth place is A backwards:
 * the pilot at K is -1 times the carrier sign at K, in both layouts and every symbol (the test compares all of them with the rules as written).
 * So a whole row is multiplied by one row of signs, which makes every pilot -1 and takes the signs off the data.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_FRONT_H
#define AVATAR_FRONT_H

#include "avatar_fx.h"
#include "avatar_phy.h"

enum {
    AVATAR_FRONT_MID = 864,       /* K = 0's place in a row */
    AVATAR_FRONT_ROW = 1760,      /* words */
    AVATAR_FRONT_HALF = AVATAR_BLOCK_SYMS / 2,
    AVATAR_FRONT_KINDS = 3,       /* first, second and third bit of a half of a tone */
    AVATAR_FRONT_PAIRS = AVATAR_WORDS_MAX / 2,
    AVATAR_FRONT_LIMIT = 127,     /* a soft value fits in 8 bits */
    AVATAR_FRONT_PHASES = 48,     /* words after which the channel filter's weights are the same again: 3 carriers, 16 words a vector */
    AVATAR_FRONT_EDGE_TAPS = 17,  /* pilot places that the carriers of the outermost vectors want */
    AVATAR_FRONT_LOW = 32, AVATAR_FRONT_HIGH = 48, AVATAR_FRONT_HIGH_AT = 1696 /* words of those vectors, and where the upper ones begin */
};

typedef struct {
    int ports;
    uint32_t signs[AVATAR_FRONT_ROW + 31];      /* symbol r's row begins at 31 - r % 32: all ones where the carrier is turned over */
    uint32_t comb[2][AVATAR_FRONT_ROW + 18];    /* all ones at every 9th and at every 18th word */
    /* The channel filter: h[n] is the sum of tap[k][n % 48] g[n + 3 (k - 6)], where g has every pilot place's value on its two neighbours too */
    avatar_ci16 tap[AVATAR_FIR_TAPS][AVATAR_FRONT_PHASES];
    /* At the ends: the sum of low[j][n] times pilot place j, and of high[j][n - 1696] times pilot place 559 + j */
    avatar_ci16 low[AVATAR_FRONT_EDGE_TAPS][AVATAR_FRONT_LOW], high[AVATAR_FRONT_EDGE_TAPS][AVATAR_FRONT_HIGH];
    /* Soft values lie by kind, symbol s of the block's first half, and carrier. The word's bytes: I of s, I of s + 6, Q of s, Q of s + 6 */
    uint32_t kind[AVATAR_CODE_N];               /* for each of a code word's bits, in the decoder's order: how many bytes on its kind begins */
    /* 32 bits' cells in 16 words, the low halves' first. Bits 0..13: the word among those of its kind; 14: Q; 15: the pair's words change places */
    uint32_t cells[AVATAR_FRONT_PAIRS][AVATAR_CODE_N / 2];
} avatar_front_tables;

/* QPSK, 16QAM and 64QAM */
static inline int avatar_front_pairs(avatar_mod m) { return avatar_mod_words(m) / 2; }
void avatar_front_tables_make(avatar_front_tables *t, avatar_mod m, int ports);

/* The decoder's order of a word's bits: place 96 c + i has code bit 96 c + (i + turn[c]) mod 96 */
extern const uint8_t avatar_front_turn[AVATAR_CODE_COLS];

#endif
