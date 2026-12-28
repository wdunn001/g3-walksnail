/*
 * sitl_wave.c: what the virtual transmitter sends for given blocks, port 0, as 32-bit floats (vtx_test.py). Input: "MODULATION PORTS", then four lines
 * "SEQUENCE USER_HEX VIDEO_HEX", - for nothing.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sitl.h"

static size_t hex(const char *t, uint8_t *to) {
    size_t n = 0;
    unsigned v;
    if (*t != '-') for (; sscanf(t + 2 * n, "%2x", &v) == 1; n++) to[n] = (uint8_t)v;
    return n;
}

int main(void) {
    static char user[16000], video[16000], mod[20];
    static uint8_t u[8000], v[8000];
    static sim_burst b;
    static cpx *out[2];
    static float f[AVATAR_BURST][2];
    sitl_cfg c;
    double at;
    if (scanf("%15s %d", mod, &b.ports) != 2) return 1;
    char text[40] = "mod=";
    strcat(text, mod);
    if (sitl_cfg_set(&c, text, &at) != 0) return 1;
    b.mod = (avatar_mod)c.mod;
    for (int k = 0; k < AVATAR_BLOCKS; k++) {
        int seq;
        if (scanf("%d %15999s %15999s", &seq, user, video) != 3) return 1;
        const size_t un = hex(user, u), vn = hex(video, v);
        sitl_block(b.data[k], avatar_mod_words(b.mod), (uint8_t)seq, u, un, v, vn);
    }
    for (int q = 0; q < 2; q++) out[q] = calloc(AVATAR_BURST, sizeof **out);
    sim_rng dice = { 1, 0, 0 };
    sim_send(&b, &dice, out);
    for (int i = 0; i < AVATAR_BURST; i++) f[i][0] = (float)creal(out[0][i]), f[i][1] = (float)cimag(out[0][i]);
    return fwrite(f, sizeof f, 1, stdout) != 1;
}
