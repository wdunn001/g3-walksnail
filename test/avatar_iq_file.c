/*
 * avatar_iq_file.c: whole bursts from a file through the receiver, for docs/avatar/check_decoder.py.
 *
 * avatar_iq_file FILE.cf32: 32-bit float I and Q at 22.4 MS/s, bursts of 119296 samples. Prints a JSON object a line for each block all of whose words are right.
 * With -v, how each block fared goes to stderr. With -clean, a block any of whose checks fails before correction is an error: a clean signal satisfies all as it is.
 * A burst without a start signal is read at its place in the file, and only its symbols with power in them.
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
    const int say = argc > 2 && !strcmp(argv[1], "-v"), clean = argc > 2 && !strcmp(argv[1], "-clean");
    int failing = 0, turned = 0, words = 0;
    FILE *f = argc > 1 ? fopen(argv[argc - 1], "rb") : NULL;
    if (!f) return 2;
    static float in[AVATAR_BURST][2];
    static avatar_ci16 x[ALL];
    static avatar_burst b;
    const avatar_ci16 *ant[1] = { x };
    for (int burst = 0; fread(in, sizeof in, 1, f) == 1; burst++) {
        /* on a 12-bit converter's scale, 14 dB below its end: by the loudest symbol, as much of a burst may be blanked */
        double p = 0;
        for (int from = 0; from + AVATAR_SYM <= AVATAR_BURST; from += AVATAR_SYM) {
            double one = 0;
            for (int k = from; k < from + AVATAR_SYM; k++) one += (double)in[k][0] * in[k][0] + (double)in[k][1] * in[k][1];
            p = fmax(p, one);
        }
        /* -clean: on a 16-bit one's, so that our own rounding adds nothing to a clean signal */
        const double by = (clean ? 3200 : 400) / sqrt(p / 2 / AVATAR_SYM), top = clean ? 32767 : 2047;
        memset(x, 0, sizeof x);
        for (int k = 0; k < AVATAR_BURST; k++) x[AHEAD + k] = (avatar_ci16){ (int16_t)lrint(fmax(-top, fmin(top, by * in[k][0]))), (int16_t)lrint(fmax(-top, fmin(top, by * in[k][1]))) };
        avatar_config cfg = avatar_config_usual(1);
        avatar_found at;
        /* what is blanked in the file (but for noise that was added) must not be taken for pilots */
        double power[AVATAR_SYMBOLS] = { 0 }, most = 0;
        for (int r = 0; r < AVATAR_SYMBOLS; r++) {
            const avatar_ci16 *s = x + AHEAD + AVATAR_START + r * AVATAR_SYM;
            for (int k = 0; k < AVATAR_SYM; k++) power[r] += s[k].i * s[k].i + s[k].q * s[k].q;
            most = fmax(most, power[r]);
        }
        for (int r = 0; r < AVATAR_SYMBOLS; r += r ? AVATAR_BLOCK_SYMS : AVATAR_HEAD) {
            const int any = power[r] > most / 16;
            if (any && !cfg.end) cfg.first = r;
            if (any) cfg.end = r + (r ? AVATAR_BLOCK_SYMS : AVATAR_HEAD);
        }
        int read = avatar_find(ant, 1, ALL, 0, 2 * AHEAD, &at) ? avatar_receive(&b, &cfg, ant, ALL, &at) : -1;
        if (read < 0) {
            if (cfg.end) {
                b.cfg = cfg;
                b.cfg.wide = cfg.end - cfg.first > AVATAR_BLOCK_SYMS; /* 9 pairs are longer than a block */
                avatar_lock_at(&b, ant, ALL, AHEAD);
                read = avatar_receive_locked(&b, ant, ALL);
            }
        }
        if (read < 0) {
            if (say) fprintf(stderr, "burst %d: not found\n", burst);
            continue;
        }
        if (say) fprintf(stderr, "burst %d: at %d, %d port(s), off %d, %.1f dB by the pilots\n", burst, b.lock.start - AHEAD, b.ports, b.off, 10 * log10((double)b.signal / (double)(b.noise + 1)));
        for (int k = 0; k < AVATAR_BLOCKS; k++) {
            const avatar_block *q = &b.block[k];
            const uint8_t *d = q->data;
            int ok = 1;
            if (say) fprintf(stderr, "  block %d: modulation %d, words right %llx of %d, %d checks failing at first, %d bits corrected, begins %02x %02x %02x %02x %02x %02x %02x %02x\n", k, q->found, (unsigned long long)q->good, q->words, q->failing, q->turned, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
            for (int w = 0; w < q->words; w++) ok &= (int)(q->good >> w & 1u);
            const int video = d[1] << 8 | d[2], user = (int)(((uint32_t)d[3] << 24 | (uint32_t)d[4] << 16 | (uint32_t)d[5] << 8 | d[6]) / 32u);
            for (int w = 0; w < q->words; w++) words += (int)(q->good >> w & 1u);
            turned += q->turned, failing += q->failing;
            if (!ok || d[7] != 0x5a || user + video > q->words * 140) continue;
            printf("{\"burst\": %d, \"block\": %d, \"ok\": true, \"seq\": %d", burst, k, d[0]);
            hex("user", d, 0, user);
            hex("video", d, user, user + video);
            printf("}\n");
        }
    }
    fclose(f);
    if (clean) fprintf(stderr, "%s: %d words, %d checks failing before correction, %d bits corrected\n", argv[argc - 1], words, failing, turned);
    return clean && (failing || turned || !words);
}
