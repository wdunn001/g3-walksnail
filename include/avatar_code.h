/*
 * avatar_code.h: the Walksnail Avatar's code words: which code bit goes where, and the decoder. There is no encoder here.
 *
 * IEEE 802.16e rate 1/2 (n = 2304, z = 96) with the checks of block row 5 odd (docs/avatar/PROTOCOL.md, 7 and 8). The same arithmetic as the fpvOS mod's
 * service/ar8030_ldpc.c behind include/avatar_ldpc.h, taken out of it so that a build with this holds nothing else of it: test/avatar_code_test.c compares
 * the two bit by bit.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_CODE_H
#define AVATAR_CODE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    AVATAR_CODE_Z = 96, AVATAR_CODE_ROWS = 12, AVATAR_CODE_COLS = 24,
    AVATAR_CODE_N = AVATAR_CODE_COLS * AVATAR_CODE_Z, /* 2304 bits, */
    AVATAR_CODE_K = AVATAR_CODE_N / 2,                /* 1152 of them data, which come first */
    AVATAR_CODE_CHECKS = AVATAR_CODE_ROWS * AVATAR_CODE_Z,
    AVATAR_CODE_ODD_ROW = 5,                          /* the block row whose checks are odd */
    AVATAR_CODE_THIRD = AVATAR_CODE_N / 3
};

/* The code bit of place p on air, both within a third of the word. The list O (7) is this one taken in another order: avatar_phy.c */
void avatar_code_order(uint16_t order[AVATAR_CODE_THIRD]);

/* How many checks of a word of hard bits (0 or 1 a byte, as sent) fail */
int avatar_code_failing(const uint8_t bits[AVATAR_CODE_N]);

/* Layered min-sum times 7/8, at most `passes`. Soft values as sent: > 0 is a 0. Returns how many checks still fail; 0: `bits` is a code word, as sent.
 * `turned` (may be NULL): how many bits are not what the soft values' signs say. */
int avatar_code_decode(const int16_t soft[AVATAR_CODE_N], int passes, uint8_t bits[AVATAR_CODE_N], int *turned);

#ifdef __cplusplus
}
#endif
#endif
