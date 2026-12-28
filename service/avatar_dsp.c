/*
 * avatar_dsp.c: the DSP's packed bits (avatar_dsp.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_dsp.h"

#include <stdlib.h>
#include <string.h>

#include "avatar_dsp_map.h"
#include "avatar_front.h"
#include "avatar_phy.h"

/* 72 groups of 16 data bits, one bit a 32-bit lane, lie in five vectors by turns: a group's bits are in vector q % 5. The first group of a vector is in the highest
 * place of the lanes' halves. The low half is the pair's first word. */
enum { GROUPS = AVATAR_CODE_K / 16, VECTORS = 5 };

uint64_t avatar_dsp_block(const uint8_t *body, int pairs, uint64_t good, uint8_t *data) {
    const avatar_phy *phy = avatar_phy_get();
    uint64_t right = 0;
    memset(data, 0, (size_t)(2 * pairs) * AVATAR_WORD_BYTES);
    for (int w = 0; w < 2 * pairs; w++) {
        const uint8_t *from = body + w % pairs * AVATAR_DSP_PAIR + AVATAR_DSP_HEAD + 2 * (w / pairs);
        uint8_t *to = data + w * AVATAR_WORD_BYTES, any = 0;
        if (!(good >> w & 1u)) continue;
        for (int q = 0; q < GROUPS; q++) {
            const int v = q % VECTORS, bit = 16 - (GROUPS - v + VECTORS - 1) / VECTORS + q / VECTORS;
            uint8_t two[2] = { 0, 0 };
            for (int lane = 0; lane < 16; lane++) {
                const uint8_t *half = from + 64 * v + 4 * lane;
                two[lane / 8] = (uint8_t)(two[lane / 8] << 1 | ((half[0] | half[1] << 8) >> bit & 1));
            }
            any |= two[0] | two[1];
            to[2 * q] = two[0], to[2 * q + 1] = two[1];
        }
        if (!any) continue;
        for (int i = 0; i < AVATAR_CODE_K; i++) to[i / 8] ^= (uint8_t)(avatar_scramble_bit(phy, w, i) << (7 - i % 8));
        right |= 1ull << w;
    }
    return right;
}

int avatar_dsp_tables(uint32_t *to) {
    avatar_front_tables *t = malloc(sizeof *t);
    if (!t) return -1;
    memset(to, 0, AD_TABLES_BYTES);
    for (int ports = 1; ports <= 2; ports++) {
        uint32_t *cells = to + (ports == 2 ? AD_CELLS_2 : AD_CELLS_1) / 4;
        for (avatar_mod m = AVATAR_QPSK; m <= AVATAR_QAM64; m++) {
            const size_t bytes = (size_t)avatar_front_pairs(m) * AD_TABLE_BYTES;
            avatar_front_tables_make(t, m, ports);
            for (int i = 0; i < AVATAR_CODE_N; i++) to[(int)(m - AVATAR_QPSK) * AVATAR_CODE_N + i] = AD_PLANES + t->kind[i]; /* the same for both */
            memcpy(cells, t->cells, bytes);
            cells += bytes / 4;
        }
    }
    free(t);
    return 0;
}
