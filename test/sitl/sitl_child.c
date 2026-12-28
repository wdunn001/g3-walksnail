/*
 * sitl_child.c: a decoder program for the "pipe:" stage (sitl_stage.c), out of the reference receiver's own functions: an example, and the proof that a decoder
 * outside of the process gives the same video.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "avatar_rx.h"

int main(void) {
    uint32_t head[4];
    avatar_ci16 *x[AVATAR_ANTS] = { 0 };
    static avatar_burst b;
    static struct { uint32_t words, none; uint64_t good; uint8_t data[AVATAR_BLOCK_BYTES_MAX]; } k[2][AVATAR_BLOCKS];
    while (fread(head, sizeof head, 1, stdin) == 1) {
        if (head[0] != 0x4c544953u || head[1] - 1 >= AVATAR_ANTS || head[2] > 1u << 20) return 1;
        const int ants = (int)head[1], n = (int)head[2];
        for (int a = 0; a < ants; a++) {
            x[a] = realloc(x[a], (size_t)(n + 1) * sizeof *x[a]);
            if (fread(x[a], sizeof *x[a], (size_t)n, stdin) != (size_t)n) return 1;
        }
        const avatar_ci16 *const from[AVATAR_ANTS] = { x[0], x[1], x[2], x[3] };
        avatar_config cfg = avatar_config_usual(ants);
        cfg.whole = 3; /* as service/avatar_receiver.c */
        uint32_t found = 0;
        for (int at = 0; found < 2;) {
            avatar_found f;
            if (!avatar_find(from, ants, n, at, n - 8192, &f)) break;
            if (f.at + AVATAR_BURST > n || avatar_receive(&b, &cfg, from, n, &f) < 0) { at = f.at + 1024; continue; }
            for (int i = 0; i < AVATAR_BLOCKS; i++) {
                k[found][i].words = (uint32_t)b.block[i].words, k[found][i].good = b.block[i].good;
                memcpy(k[found][i].data, b.block[i].data, AVATAR_BLOCK_BYTES_MAX);
            }
            found++, at = f.at + AVATAR_BURST - 1024;
        }
        fwrite(&found, 4, 1, stdout);
        fwrite(k, sizeof k[0], found, stdout);
        fflush(stdout);
    }
    return 0;
}
