/*
 * avatar_phy.c: the sequences and orders of avatar_phy.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_phy.h"

#include <string.h>

enum { PERIOD = 2047 };

static int floor_div(int a, int b) { return a >= 0 ? a / b : -((b - 1 - a) / b); }

/* 4.2. K = 0 is no place of the grid, so a symbol's pilots are 192 in a row of it */
static int pilot_phase(int ports, int r) {
    const int p = r / 2;
    int at;
    if (ports == 2 && r % 2) at = 1903 + floor_div(1364 * (p - 1), 3) - (p % 3 == 1);
    else at = 1903 + 682 * r / 3;
    return (at + (r >= 32 ? 231 : 0)) % PERIOD;
}

static void make(avatar_phy *t) {
    static const uint8_t p0[11] = { 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0 }, a0[11] = { 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0 };
    uint8_t p[PERIOD], a[PERIOD];
    for (int n = 0; n < PERIOD; n++) {
        p[n] = n < 11 ? p0[n] : (uint8_t)(p[n - 2] ^ p[n - 3] ^ p[n - 10] ^ p[n - 11]);
        a[n] = n < 11 ? a0[n] : (uint8_t)(a[n - 9] ^ a[n - 11]);
    }
    for (int c = 0; c < AVATAR_START_TONES; c++) {
        const int one = a[1876 - c] ^ (c < 432) ^ (c == AVATAR_START_TONES - 1);
        t->start[c] = one ? -1 : 1;
    }
    for (int ports = 1; ports <= 2; ports++) {
        for (int n = 0; n < 3; n++) {
            const int first = avatar_grid_first(ports, ports * n);
            uint8_t is[AVATAR_TONES] = { 0 };
            for (int m = 0; m < AVATAR_PILOTS; m++) {
                const int at = avatar_place(3 * (first + 3 * m) - 862);
                t->pilot_place[ports - 1][n][m] = (uint16_t)at;
                is[at] = 1;
            }
            for (int i = 0, d = 0; i < AVATAR_TONES; i++) if (!is[i]) t->data_place[ports - 1][n][d++] = (uint16_t)i;
        }
        for (int r = 0; r < AVATAR_SYMBOLS; r++) {
            for (int m = 0; m < AVATAR_PILOTS; m++) t->pilot_sign[ports - 1][r][m] = p[(pilot_phase(ports, r) + m) % PERIOD] ? 1 : -1;
        }
    }
    for (int r = 0; r < AVATAR_SYMBOLS; r++) {
        for (int i = 0; i < AVATAR_TONES; i++) t->sign[r][i] = a[(1758 + r % 32 - avatar_carrier(i) + PERIOD) % PERIOD] ? -1 : 1;
    }
    /* ar8030_ldpc.c's list k_in_third, read off its map for two words, where place p has entry p mod 768 */
    uint16_t at[2 * AR8030_LDPC_N], list[768];
    ar8030_interleaver(0, at);
    for (int c = 0; c < 2 * AR8030_LDPC_N; c++) list[at[c] % 768] = (uint16_t)(c % 768);
    for (int i = 0; i < 768; i++) t->order[i] = list[(383 + 239 * i) % 768];
    for (int n = 0; n < 32767; n++) t->scramble[n] = n < 15 ? 1 : t->scramble[n - 14] ^ t->scramble[n - 15];
}

const avatar_phy *avatar_phy_get(void) {
    static avatar_phy t;
    static int made;
    if (!made) make(&t);
    made = 1;
    return &t;
}

avatar_at avatar_bit_at(avatar_mod m, int word, int i) {
    const int u = AR8030_LDPC_N * word + i;
    if (m == AVATAR_BPSK2) {
        const int n = (int)(2593ll * u % 9216);
        return (avatar_at){ (uint16_t)(n / 768 * AVATAR_DATA + 767 - n % 768), 0 };
    }
    const int bits = avatar_mod_bits(m), n = (int)(5185ll * (u / bits) % AVATAR_BLOCK_TONES);
    return (avatar_at){ (uint16_t)(n / AVATAR_DATA * AVATAR_DATA + AVATAR_DATA - 1 - n % AVATAR_DATA), (uint8_t)(bits - 1 - u % bits) };
}
