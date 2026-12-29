/*
 * avatar_phy.h: the Walksnail Avatar 20 MHz video burst, its numbers and its orders. Written from docs/avatar/PROTOCOL.md (sections are given),
 * with the code and the bit order within a code word of avatar_code.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_PHY_H
#define AVATAR_PHY_H

#include <stdint.h>

#include "avatar_code.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    AVATAR_RATE_HZ = 22400000,
    AVATAR_FFT = 2048, AVATAR_CP = 256, AVATAR_SYM = AVATAR_FFT + AVATAR_CP,
    AVATAR_TONES = 1728,             /* places 0..1727: carriers K = -864..-1, 1..864 */
    AVATAR_PILOTS = 192, AVATAR_DATA = 1536, /* of a symbol */
    AVATAR_SYMBOLS = 50, AVATAR_HEAD = 2,    /* of a burst: two header symbols, then */
    AVATAR_BLOCKS = 4, AVATAR_BLOCK_SYMS = 12,
    AVATAR_BLOCK_TONES = AVATAR_BLOCK_SYMS * AVATAR_DATA, /* 18,432 */
    AVATAR_START_SYM = 1024, AVATAR_START_TONES = 864,    /* the start signal: one symbol four times */
    AVATAR_START = 4 * AVATAR_START_SYM,
    AVATAR_BODY = AVATAR_SYMBOLS * AVATAR_SYM,
    AVATAR_BURST = AVATAR_START + AVATAR_BODY, /* 119,296 samples */
    AVATAR_WORDS_MAX = 48,                   /* code words of a block at 64QAM */
    AVATAR_WORD_BYTES = AVATAR_CODE_K / 8,   /* 144 */
    AVATAR_BLOCK_BYTES_MAX = AVATAR_WORDS_MAX * AVATAR_WORD_BYTES,
    AVATAR_GRID = 576                        /* the carriers K = 3 j - 862 that are pilots in some symbol */
};

/* How a block is modulated. Its number of code words is 8 per bit of a tone, and 4 at BPSK with two copies. */
typedef enum { AVATAR_BPSK2 = 0, AVATAR_BPSK, AVATAR_QPSK, AVATAR_QAM16, AVATAR_QAM64, AVATAR_MODS } avatar_mod;
static inline int avatar_mod_bits(avatar_mod m) { return m == AVATAR_QAM64 ? 6 : m == AVATAR_QAM16 ? 4 : m == AVATAR_QPSK ? 2 : 1; }
static inline int avatar_mod_words(avatar_mod m) { return m == AVATAR_BPSK2 ? 4 : 8 * avatar_mod_bits(m); }

static inline int avatar_carrier(int place) { return place < 864 ? place - 864 : place - 863; }
static inline int avatar_place(int k) { return k < 0 ? k + 864 : k + 863; }

/* A pilot's place in the grid, in its symbol r: pilots m = 0..191 lie at j = first + 3 m (4.1) */
static inline int avatar_grid_first(int ports, int r) {
    static const uint8_t two[3] = { 2, 0, 1 };
    return ports == 2 ? two[r / 2 % 3] : 2 - r % 3;
}
/* Which port sends pilot m of symbol r in the two-port layout (4.3) */
static inline int avatar_pilot_port(int r, int m) { return (m ^ r ^ 1) & 1; }

typedef struct {
    int8_t   start[AVATAR_START_TONES];                      /* the start signal's signs, by ascending carrier (14) */
    uint16_t pilot_place[2][3][AVATAR_PILOTS];               /* [ports - 1][symbol, or pair, mod 3] */
    uint16_t data_place[2][3][AVATAR_DATA];
    int8_t   pilot_sign[2][AVATAR_SYMBOLS][AVATAR_PILOTS];   /* +-1 (4.2) */
    int8_t   sign[AVATAR_SYMBOLS][AVATAR_TONES];             /* what a data tone was multiplied by (5) */
    uint16_t order[AVATAR_CODE_K / 3 * 2];                   /* O (7): code bit of transmitted bit i, in its third */
    uint8_t  scramble[32767];                                /* S (9) */
} avatar_phy;

const avatar_phy *avatar_phy_get(void); /* lazy init via pthread_once; safe concurrent first calls; eager call before threads is still fine */

/* Where on air bit i (0..2303) of a block's code word is sent (7): which tone, counted 1536 a symbol, and which of its bits: 0 is I's most significant one,
 * bits / 2 is Q's. AVATAR_BPSK2: the first copy, the second is 768 tones on. The code bit is order[i % 768] + 768 * (i / 768). */
typedef struct { uint16_t tone; uint8_t bit; } avatar_at;
avatar_at avatar_bit_at(avatar_mod m, int word, int i);

/* The scrambler's bit on data bit `bit` of a block's word (9) */
static inline uint8_t avatar_scramble_bit(const avatar_phy *p, int word, int bit) { return p->scramble[(5097 + AVATAR_CODE_K * word + bit) % 32767]; }

#ifdef __cplusplus
}
#endif
#endif
