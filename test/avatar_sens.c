/*
 * avatar_sens.c: how much signal the receiver needs, beside a floating-point one whose parts are ideal at first and then given up one by one, and beside itself with
 * a part left out. All receivers get the same samples. The numbers are in docs/avatar-rx.md.
 *
 * avatar_sens BURSTS [CASE ...]: the SNR of a carrier at one antenna at which 1 code word in 100 is lost (found by going down in steps of 0.25 dB)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_sim.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { WORKERS = 4, POINTS = 72, SAMPLES = 4096 + AVATAR_BURST + 2048 };
#define WANT 0.01

typedef struct { const char *name; int fixed; sim_float f; avatar_config c; } way;
#define FL(...) .fixed = 0, .f = { __VA_ARGS__ }
#define USUAL .wide = 1, .passes = 12, .whole = 1, .follow = 1, .common = 1, .weigh = 1, .mod = -1
#pragma GCC diagnostic ignored "-Woverride-init"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define FX(...) .fixed = 1, .c = { USUAL, __VA_ARGS__ }

static const way k_steps[] = {
    { "float: all known, exact, sum-product 50", FL(.know_time = 1, .know_channel = 1, .exact = 1, .sum_product = 1, .passes = 50, .wide = 1) },
    { "  soft bits by the nearest points", FL(.know_time = 1, .know_channel = 1, .sum_product = 1, .passes = 50, .wide = 1) },
    { "  min-sum times 7/8, 50 passes", FL(.know_time = 1, .know_channel = 1, .passes = 50, .wide = 1) },
    { "  min-sum, 12 passes", FL(.know_time = 1, .know_channel = 1, .passes = 12, .wide = 1) },
    { "  channel measured, 9 symbols", FL(.know_time = 1, .passes = 12, .wide = 1) },
    { "  time and carrier measured", FL(.passes = 12, .wide = 1) },
    { "fixed point", FX(.limit = 0) },
};
static const way k_less[] = {
    { "fixed point", FX(.limit = 0) },
    { "  bad blocks again over 3 symbols", FX(.again = 1) },
    { "  6 passes", FX(.passes = 6) },
    { "  8 passes", FX(.passes = 8) },
    { "  25 passes", FX(.passes = 25) },
    { "  channel over 3 symbols", FX(.wide = 0) },
    { "  no common phase", FX(.common = 0) },
    { "  carrier and clock not followed", FX(.follow = 0) },
    { "  soft bits at most 127", FX(.limit = 127) },
    { "  soft bits at most 63", FX(.limit = 63) },
    { "  soft bits at most 31", FX(.limit = 31) },
    { "float: nearest pilot place, no filter", FL(.passes = 12, .wide = 1, .nearest = 1) },
    { "float: one channel a block", FL(.passes = 12, .wide = 1, .still = 1) },
};
static const way k_ants[] = {
    { "float: all measured", FL(.passes = 12, .wide = 1) },
    { "fixed point", FX(.limit = 0) },
    { "  antennas not weighed", FX(.weigh = 0) },
};
static const way k_way[] = {
    { "float: all known, min-sum 12", FL(.know_time = 1, .know_channel = 1, .passes = 12, .wide = 1) },
    { "float: all measured", FL(.passes = 12, .wide = 1) },
    { "fixed point", FX(.limit = 0) },
    { "  channel over 3 symbols", FX(.wide = 0) },
    { "  bad blocks again over 3 symbols", FX(.again = 1) },
    { "  no common phase", FX(.common = 0) },
    { "  carrier and clock not followed", FX(.follow = 0) },
    { "float: one channel a block", FL(.passes = 12, .wide = 1, .still = 1) },
};
#define SET(k) k, sizeof k / sizeof k[0]

typedef struct {
    const char *name;
    avatar_mod mod;
    int ports, ants;
    double from;                      /* dB: the highest tried */
    const way *ways;
    size_t n;
    double hz, ppm, walk, dc, level;  /* level 0: 350 */
    double echo, delay, doppler;      /* second path: amplitude, samples; paths at +- doppler */
    double loud;                      /* antenna 1's noise power, times */
} trial;
static const trial k_trials[] = {
    { "steps-qpsk", AVATAR_QPSK, 1, 1, 5, SET(k_steps) }, { "steps-16qam", AVATAR_QAM16, 1, 1, 11, SET(k_steps) }, { "steps-64qam", AVATAR_QAM64, 1, 1, 17, SET(k_steps) },
    { "steps-qpsk-2ports", AVATAR_QPSK, 2, 1, 5, SET(k_steps) }, { "steps-64qam-2ports", AVATAR_QAM64, 2, 1, 18, SET(k_steps) },
    { "less-qpsk", AVATAR_QPSK, 1, 1, 6, SET(k_less) }, { "less-64qam", AVATAR_QAM64, 1, 1, 19, SET(k_less) }, { "less-16qam-2ports", AVATAR_QAM16, 2, 1, 13, SET(k_less) },
    { "2ants-qpsk", AVATAR_QPSK, 1, 2, 3, SET(k_ants) }, { "4ants-qpsk", AVATAR_QPSK, 1, 4, 1, SET(k_ants) }, { "4ants-64qam-2ports", AVATAR_QAM64, 2, 4, 12, SET(k_ants) },
    { "2ants-one-10dB-worse-qpsk", AVATAR_QPSK, 1, 2, 7, SET(k_ants), .loud = 10 },
    { "carrier-20khz-qpsk", AVATAR_QPSK, 1, 1, 6, SET(k_way), .hz = 20000 }, { "carrier-20khz-64qam", AVATAR_QAM64, 1, 1, 19, SET(k_way), .hz = 20000 },
    { "clock-20ppm-qpsk", AVATAR_QPSK, 1, 1, 6, SET(k_way), .ppm = 20 }, { "clock-20ppm-64qam", AVATAR_QAM64, 1, 1, 21, SET(k_way), .ppm = 20 },
    { "echo-40-qpsk", AVATAR_QPSK, 1, 1, 12, SET(k_way), .echo = 0.7, .delay = 40 }, { "echo-90-qpsk", AVATAR_QPSK, 1, 1, 12, SET(k_way), .echo = 0.7, .delay = 90 },
    { "echo-40-64qam", AVATAR_QAM64, 1, 1, 24, SET(k_way), .echo = 0.5, .delay = 40 }, { "echo-130-qpsk", AVATAR_QPSK, 1, 1, 14, SET(k_way), .echo = 0.5, .delay = 130 },
    { "moving-200hz-qpsk", AVATAR_QPSK, 1, 1, 12, SET(k_way), .echo = 0.5, .delay = 20, .doppler = 100 },
    { "moving-1000hz-qpsk", AVATAR_QPSK, 1, 1, 14, SET(k_way), .echo = 0.5, .delay = 20, .doppler = 500 },
    { "moving-200hz-64qam", AVATAR_QAM64, 1, 1, 26, SET(k_way), .echo = 0.5, .delay = 20, .doppler = 100 },
    { "moving-1000hz-64qam", AVATAR_QAM64, 1, 1, 30, SET(k_way), .echo = 0.5, .delay = 20, .doppler = 500 },
    { "phase-noise-64qam", AVATAR_QAM64, 1, 1, 22, SET(k_way), .walk = 0.03 }, { "weak-12-steps-64qam", AVATAR_QAM64, 1, 1, 19, SET(k_way), .level = 12 },
};

typedef struct {
    const trial *t;
    int point, bursts, next;
    pthread_mutex_t lock;
    long words, lost[16], unfound[16];
    int skip[16];
} job;

static void *work(void *ctx) {
    job *j = ctx;
    const trial *t = j->t;
    cpx *out[2];
    avatar_ci16 *x[AVATAR_ANTS];
    avatar_burst *b = malloc(sizeof *b);
    sim_burst *s = malloc(sizeof *s);
    for (int k = 0; k < 2; k++) out[k] = malloc(AVATAR_BURST * sizeof **out);
    for (int k = 0; k < AVATAR_ANTS; k++) x[k] = malloc(SAMPLES * sizeof **x);
    const avatar_ci16 *in[AVATAR_ANTS] = { x[0], x[1], x[2], x[3] };
    for (;;) {
        pthread_mutex_lock(&j->lock);
        const int k = j->next++;
        pthread_mutex_unlock(&j->lock);
        if (k >= j->bursts) break;
        sim_rng rng = { 1000003ull * (uint64_t)(j->point + 1) + (uint64_t)k * 7919u, 0, 0 };
        memset(s, 0, sizeof *s);
        s->mod = t->mod, s->ports = t->ports;
        sim_random(s, &rng);
        sim_send(s, &rng, out);
        sim_path p;
        sim_path_plain(&p, t->from - 0.25 * j->point);
        p.at = 3300, p.part = sim_uniform(&rng), p.carrier_hz = t->hz * (k & 1 ? -1 : 1), p.ppm = t->ppm * (k & 2 ? -1 : 1), p.phase_noise = t->walk;
        if (t->level > 0) p.level = t->level;
        if (t->loud > 0) p.loud[1] = t->loud;
        const double all = 1 / sqrt(1 + t->echo * t->echo);
        p.paths = t->echo > 0 ? 2 : 1;
        for (int a = 0; a < t->ants; a++) {
            for (int q = 0; q < p.paths; q++) {
                const cpx g = cexp(I * 6.283185307179586 * sim_uniform(&rng)) * all * (q ? t->echo : 1);
                p.path[q].gain[a][0] = g, p.path[q].gain[a][1] = g * I;
                p.path[q].delay = q * t->delay, p.path[q].hz = q ? -t->doppler : t->doppler;
            }
        }
        sim_receive(&p, t->ports, out, &rng, t->ants, x, SAMPLES);
        const int all_words = AVATAR_BLOCKS * avatar_mod_words(t->mod);
        long lost[16] = { 0 }, unfound[16] = { 0 };
        for (size_t w = 0; w < t->n; w++) {
            if (j->skip[w]) continue;
            int right = 0;
            if (!t->ways[w].fixed) {
                uint8_t good[AVATAR_BLOCKS][AVATAR_WORDS_MAX];
                right = sim_float_receive(&t->ways[w].f, &p, s, t->ants, in, SAMPLES, good);
            } else {
                avatar_config c = t->ways[w].c;
                avatar_found f;
                c.ants = t->ants;
                if (!avatar_find(in, t->ants, SAMPLES, 0, 6000, &f) || avatar_receive(b, &c, in, SAMPLES, &f) < 0) unfound[w]++;
                else for (int q = 0; q < AVATAR_BLOCKS; q++) for (int v = 0; v < avatar_mod_words(t->mod); v++) {
                    right += b->block[q].found == (int)t->mod && (b->block[q].good >> v & 1u) && !memcmp(b->block[q].data + 144 * v, s->data[q] + 144 * v, 144);
                }
            }
            lost[w] = all_words - right;
        }
        pthread_mutex_lock(&j->lock);
        j->words += all_words;
        for (size_t w = 0; w < t->n; w++) j->lost[w] += lost[w], j->unfound[w] += unfound[w];
        pthread_mutex_unlock(&j->lock);
    }
    for (int k = 0; k < 2; k++) free(out[k]);
    for (int k = 0; k < AVATAR_ANTS; k++) free(x[k]);
    free(b), free(s);
    return NULL;
}

int main(int argc, char **argv) {
    const int bursts = argc > 1 ? atoi(argv[1]) : 20;
    setvbuf(stdout, NULL, _IOLBF, 0);
    (void)avatar_phy_get();
    for (size_t i = 0; i < sizeof k_trials / sizeof k_trials[0]; i++) {
        const trial *t = &k_trials[i];
        int asked = argc <= 2;
        for (int a = 2; a < argc; a++) asked |= !strcmp(argv[a], t->name);
        if (!asked) continue;
        double was[16], at[16];
        long unfound[16] = { 0 };
        int skip[16] = { 0 };
        size_t left = t->n;
        for (size_t w = 0; w < t->n; w++) was[w] = -1, at[w] = NAN;
        for (int point = 0; point < POINTS && left; point++) {
            job j = { .t = t, .point = point, .bursts = bursts, .lock = PTHREAD_MUTEX_INITIALIZER };
            pthread_t th[WORKERS];
            memcpy(j.skip, skip, sizeof skip);
            for (int k = 0; k < WORKERS; k++) pthread_create(&th[k], NULL, work, &j);
            for (int k = 0; k < WORKERS; k++) pthread_join(th[k], NULL);
            for (size_t w = 0; w < t->n; w++) {
                if (skip[w]) continue;
                const double e = (double)(j.lost[w] ? j.lost[w] : 0.5) / (double)j.words;
                unfound[w] += j.unfound[w];
                if (e >= WANT) {
                    const double db = t->from - 0.25 * point;
                    /* on a straight line between the two, by the logarithm */
                    if (point) at[w] = db + 0.25 * log(e / WANT) / log(e / was[w]);
                    skip[w] = 1, left--;
                }
                was[w] = e;
            }
        }
        printf("\n%s: %d bits a tone, %d port(s), %d antenna(s), %d bursts a point\n", t->name, avatar_mod_bits(t->mod), t->ports, t->ants, bursts);
        for (size_t w = 0; w < t->n; w++) {
            if (isnan(at[w])) printf("  %-42s not at %.0f dB\n", t->ways[w].name, t->from);
            else printf("  %-42s %6.2f dB  %+5.2f%s\n", t->ways[w].name, at[w], at[w] - at[0], unfound[w] ? "  (some bursts not found)" : "");
        }
    }
    return 0;
}
