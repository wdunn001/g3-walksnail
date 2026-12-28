/*
 * avatar_front.c: see avatar_front.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_front.h"

#include <string.h>

enum { MID = AVATAR_FRONT_MID, ROW = AVATAR_FRONT_ROW, Z = AVATAR_CODE_Z, N = AVATAR_CODE_N };

const uint8_t avatar_front_turn[AVATAR_CODE_COLS] = { 43, 11, 7, 65, 83, 66, 2, 41, 39, 49, 70, 26, 7 }; /* the rest are 0 */

static int row_place(int place) { return place < MID ? place : place + 1; }

void avatar_front_tables_make(avatar_front_tables *t, avatar_mod m, int ports) {
    const avatar_phy *phy = avatar_phy_get();
    const int half = avatar_mod_bits(m) / 2;
    memset(t, 0, sizeof *t);
    t->ports = ports;
    /* Symbol r + 1's signs are symbol r's one carrier on (5): 32 symbols' lie in one row */
    for (int r = 0; r < 32; r++) for (int i = 0; i < AVATAR_TONES; i++) t->signs[31 - r + row_place(i)] = phy->sign[r][i] < 0 ? ~0u : 0u;
    for (int j = 0; j < ROW + 18; j++) t->comb[0][j] = j % 9 ? 0u : ~0u, t->comb[1][j] = j % 18 ? 0u : ~0u;
    for (int i = 0; i < AVATAR_TONES; i++) {
        const int n = row_place(i), first = avatar_fir_first[i];
        for (int k = 0; k < AVATAR_FIR_TAPS; k++) {
            const avatar_ci16 w = { avatar_fir[avatar_fir_row[i]][k], 0 };
            if (n < AVATAR_FRONT_LOW) t->low[first + k][n] = w;
            else if (n >= AVATAR_FRONT_HIGH_AT) t->high[first + k - (AVATAR_GRID - AVATAR_FRONT_EDGE_TAPS)][n - AVATAR_FRONT_HIGH_AT] = w;
            else t->tap[k][n % AVATAR_FRONT_PHASES] = w;
        }
    }
    for (int p = 0; p < avatar_front_pairs(m); p++) {
        for (int i = 0; i < N; i++) {
            const avatar_at at = avatar_bit_at(m, p, i);
            const int code = phy->order[i % 768] + i / 768 * 768, c = code / Z, to = c * Z + (code % Z - avatar_front_turn[c] + Z) % Z;
            const int s = at.tone / AVATAR_DATA, r = AVATAR_HEAD + s;
            const int place = phy->data_place[ports - 1][ports == 2 ? r / 2 % 3 : r % 3][at.tone % AVATAR_DATA];
            const uint32_t cell = (uint32_t)(s % AVATAR_FRONT_HALF * ROW + row_place(place)) | (at.bit >= half ? 0x4000u : 0u) | (s >= AVATAR_FRONT_HALF ? 0x8000u : 0u);
            t->cells[p][to / 32 * 16 + to % 16] |= cell << to % 32 / 16 * 16;
            t->kind[to] = (uint32_t)(at.bit % half * AVATAR_FRONT_HALF * ROW * 4);
        }
    }
}
