/*
 * avatar_iq_file.c: whole bursts from a file through the receiver, for docs/avatar/check_decoder.py.
 *
 * avatar_iq_file FILE.cf32: 32-bit float I and Q at 22.4 MS/s, bursts of 119296 samples. Prints a JSON object a line for each block all of whose words are right.
 * With -v, how each block fared goes to stderr.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { AHEAD = 4096, ALL = AHEAD + AVATAR_BURST + 1024 };

static void hex(const char *name, const uint8_t *data, int from, int to) {
    printf(", \"%s\": \"", name);
    for (int k = from; k < to; k++) printf("%02x", data[k / 280 * 288 + 8 + k % 280]);
    printf("\"");
}

int main(int argc, char **argv) {
    const int say = argc > 2 && !strcmp(argv[1], "-v");
    FILE *f = argc > 1 ? fopen(argv[argc - 1], "rb") : NULL;
    if (!f) return 2;
    static float in[AVATAR_BURST][2];
    static avatar_ci16 x[ALL];
    static avatar_burst b;
    const avatar_ci16 *ant[1] = { x };
    for (int burst = 0; fread(in, sizeof in, 1, f) == 1; burst++) {
        double p = 0;
        for (int k = 0; k < AVATAR_BURST; k++) p += (double)in[k][0] * in[k][0] + (double)in[k][1] * in[k][1];
        const double by = 400 / sqrt(p / 2 / AVATAR_BURST); /* a 12-bit converter's */
        memset(x, 0, sizeof x);
        for (int k = 0; k < AVATAR_BURST; k++) x[AHEAD + k] = (avatar_ci16){ (int16_t)lrint(fmax(-2048, fmin(2047, by * in[k][0]))), (int16_t)lrint(fmax(-2048, fmin(2047, by * in[k][1]))) };
        const avatar_config cfg = avatar_config_usual(1);
        avatar_found at;
        if (!avatar_find(ant, 1, ALL, 0, 2 * AHEAD, &at) || avatar_receive(&b, &cfg, ant, ALL, &at) < 0) {
            if (say) fprintf(stderr, "burst %d: not found\n", burst);
            continue;
        }
        if (say) fprintf(stderr, "burst %d: at %d, %d port(s), off %d, %.1f dB by the pilots\n", burst, b.lock.start - AHEAD, b.ports, b.off, 10 * log10((double)b.signal / (double)(b.noise + 1)));
        for (int k = 0; k < AVATAR_BLOCKS; k++) {
            const avatar_block *q = &b.block[k];
            const uint8_t *d = q->data;
            int ok = 1;
            if (say) fprintf(stderr, "  block %d: modulation %d, words right %llx of %d, begins %02x %02x %02x %02x %02x %02x %02x %02x\n", k, q->found, (unsigned long long)q->good, q->words, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
            for (int w = 0; w < q->words; w++) ok &= (int)(q->good >> w & 1u);
            const int video = d[1] << 8 | d[2], user = (int)(((uint32_t)d[3] << 24 | (uint32_t)d[4] << 16 | (uint32_t)d[5] << 8 | d[6]) / 32u);
            if (!ok || d[7] != 0x5a || user + video > q->words * 140) continue;
            printf("{\"burst\": %d, \"block\": %d, \"ok\": true, \"seq\": %d", burst, k, d[0]);
            hex("user", d, 0, user);
            hex("video", d, user, user + video);
            printf("}\n");
        }
    }
    fclose(f);
    return 0;
}
