/*
 * sitl_air.c: what lies between transmitters and the sample ring (sitl.h): paths that fade and move, carrier and clocks apart, strangers on the channel, the
 * receiver's noise, its gain, its converter. In single precision and by pieces of 32 samples, so that thousands of bursts can be sent.
 *
 * Amplitudes are in steps of the 12-bit converter at the most gain. What is made up here and not known of the goggles: the noise floor, the front end's
 * selectivity (all or nothing), that the gain changes at once and turns no phase, and noise that is white.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "sitl.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { RING = 1 << 19, PIECE = 32, TAPS = 32, PHASES = 1024, PAD = 64, READY = 256, TABLE = 1 << 16, WAVES = 8 };
#define TAU 6.283185307179586477

typedef struct { float hz, turn; } wave; /* Doppler as a part of the spread, phase */
struct sitl_air {
    float    re[4][RING], im[4][RING];
    uint64_t at;                        /* the next sample to be made */
    double   khz;
    sim_rng  rng;
    float    table[2 * TABLE];
    float    out[4][2][READY];
    int      left;
    wave     fade[2][2][4][2][WAVES];   /* own or another's, path, antenna, port */
    float    still[2][2][4][2];
    double   walk;
    uint64_t wifi_from, wifi_to;
    float    (*beacon)[2];              /* 40 of 4 * 5247 samples, mean power 1 */
    int      beacons, beacon_next;
};
enum { BEACON = 5247 };

static float g_sinc[PHASES + 1][TAPS];

static void sinc_make(void) {
    if (g_sinc[0][TAPS / 2 - 1] != 0) return;
    for (int p = 0; p <= PHASES; p++) {
        for (int k = 0; k < TAPS; k++) {
            const double at = k - (TAPS / 2 - 1) - (double)p / PHASES, u = at / (TAPS / 2);
            double i0 = 0, term = 1, top = 0, tt = 1; /* Kaiser window, 6 */
            const double q = u * u >= 1 ? 0 : 6 * sqrt(1 - u * u);
            for (int j = 1; j < 30; j++) i0 += term, top += tt, term *= q * q / 4 / (j * j), tt *= 36.0 / 4 / (j * j);
            g_sinc[p][k] = (float)((fabs(at) < 1e-9 ? 1 : sin(TAU / 2 * at) / (TAU / 2 * at)) * i0 / top);
        }
    }
}

sitl_air *sitl_air_new(uint64_t from, uint64_t seed, const char *beacons) {
    sitl_air *a = calloc(1, sizeof *a);
    if (!a) return NULL;
    sinc_make();
    a->at = from;
    a->rng.s = seed ^ 0x5151;
    for (int i = 0; i < TABLE; i++) a->table[i] = a->table[i + TABLE] = (float)sim_gauss(&a->rng);
    for (int o = 0; o < 2; o++) for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) for (int q = 0; q < 2; q++) {
        a->still[o][p][n][q] = (float)(TAU * sim_uniform(&a->rng));
        for (int w = 0; w < WAVES; w++) a->fade[o][p][n][q][w] = (wave){ (float)cos(TAU * (w + sim_uniform(&a->rng)) / WAVES), (float)(TAU * sim_uniform(&a->rng)) };
    }
    a->wifi_from = a->wifi_to = from;
    FILE *f = beacons ? fopen(beacons, "rb") : NULL;
    if (f) {
        /* 5.6 MS/s to 22.4, 2.5 MHz up. Samples 0 to 766 are not known (11.3): the training symbol stands in for them, which is more like a start signal than they can be */
        static int8_t raw[40 * BEACON][2];
        a->beacons = (int)(fread(raw, 2 * BEACON, 40, f));
        fclose(f);
        a->beacon = malloc((size_t)(a->beacons * 4 * BEACON + 1) * sizeof *a->beacon);
        for (int b = 0; b < a->beacons; b++) {
            static float x[BEACON + TAPS][2];
            double e = 0;
            for (int i = 0; i < BEACON; i++) {
                const int from_i = i < 767 ? 767 + (i + 1) % 512 : i;
                for (int c = 0; c < 2; c++) x[i + TAPS / 2][c] = raw[b * BEACON + from_i][c], e += x[i + TAPS / 2][c] * x[i + TAPS / 2][c] / BEACON;
            }
            for (int i = 0; i < 4 * BEACON; i++) {
                const float *h = g_sinc[i % 4 * PHASES / 4];
                double s[2] = { 0, 0 };
                for (int k = 0; k < TAPS; k++) {
                    const int at = i / 4 + k + 1;
                    if (at < BEACON + TAPS) s[0] += x[at][0] * h[k], s[1] += x[at][1] * h[k];
                }
                const double t = TAU * fmod(2.5e6 / SITL_HZ * i, 1), g = 1 / sqrt(e);
                a->beacon[b * 4 * BEACON + i][0] = (float)(g * (s[0] * cos(t) - s[1] * sin(t)));
                a->beacon[b * 4 * BEACON + i][1] = (float)(g * (s[0] * sin(t) + s[1] * cos(t)));
            }
        }
    }
    return a;
}

void sitl_air_free(sitl_air *a) {
    if (a) free(a->beacon);
    free(a);
}

void sitl_air_tune(sitl_air *a, double khz) { a->khz = khz; }

/* The burst's amplitude at the most gain. snr is a carrier's: they have 1728 of the noise's 2048 parts */
static double strength(const sitl_cfg *c, int ant) {
    const double off[4] = { c->ant0, c->ant1, c->ant2, c->ant3 };
    return sqrt(pow(10, (c->floor + c->snr + off[ant]) / 10) * 1728 / 2048);
}

void sitl_air_add(sitl_air *a, const sitl_cfg *c, cpx *const *x, int ports, int n, double at, double gain, int own) {
    static float *in[2][2], *tr, *ti;
    static int room;
    const double away = own || c->vtx_khz == a->khz ? (c->vtx_khz - a->khz) * 1000 : 0;
    if (fabs(away) >= 20e6) return;
    if (room < n + 2 * PAD) {
        room = n + 2 * PAD;
        for (int q = 0; q < 4; q++) in[q / 2][q % 2] = realloc(in[q / 2][q % 2], (size_t)room * sizeof(float));
        tr = realloc(tr, (size_t)(room + PIECE) * sizeof(float)), ti = realloc(ti, (size_t)(room + PIECE) * sizeof(float));
    }
    for (int q = 0; q < ports; q++) {
        memset(in[q][0], 0, (size_t)room * sizeof(float)), memset(in[q][1], 0, (size_t)room * sizeof(float));
        for (int i = 0; i < n; i++) in[q][0][PAD + i] = (float)creal(x[q][i]), in[q][1][PAD + i] = (float)cimag(x[q][i]);
    }
    const double ppm = own ? c->ppm : c->other_ppm, cfo = own ? c->cfo : -2 * c->cfo - 3000;
    const int paths = own && c->echo > 0 ? 2 : 1;
    const double line = own && c->fade_hz > 0 ? sqrt(pow(10, c->rice / 10) / (1 + pow(10, c->rice / 10))) : 1, rest = sqrt(1 - line * line) / sqrt(WAVES);
    for (int p = 0; p < paths; p++) {
        const double t0 = at + (p ? c->echo_at : 0), hz = cfo + away + (p ? -c->doppler : own ? c->doppler : 0), size = gain * (p ? c->echo : 1);
        const int64_t first = (int64_t)floor(t0) - TAPS / 2;
        const int pieces = (n + TAPS + PIECE) / PIECE;
        double walk = a->walk;
        for (int k = 0; k < pieces; k++) {
            const int64_t s = first + (int64_t)k * PIECE;
            if (s < (int64_t)a->at || s + PIECE >= (int64_t)a->at + RING) continue; /* over, or too far ahead */
            const double pos = ((double)s - t0) * (1 + ppm * 1e-6), whole = floor(pos);
            const float *h = g_sinc[(int)((pos - whole) * PHASES + 0.5)];
            const long base = (long)whole - (TAPS / 2 - 1) + PAD;
            if (base < 0 || base + PIECE + TAPS >= room) continue;
            float cs[PIECE], sn[PIECE];
            if (own && p == 0 && c->phase_noise > 0) walk = a->walk += c->phase_noise * sqrt(PIECE / 2304.0) * sim_gauss(&a->rng);
            const double turn = TAU * fmod(hz / SITL_HZ * (double)s, 1) + (own ? walk : 0), step = TAU * hz / SITL_HZ;
            for (int i = 0; i < PIECE; i++) cs[i] = (float)cos(turn + step * i), sn[i] = (float)sin(turn + step * i);
            for (int q = 0; q < ports; q++) {
                float yr[PIECE] = { 0 }, yi[PIECE] = { 0 }, zr[PIECE], zi[PIECE];
                const float *re = in[q][0] + base, *im = in[q][1] + base;
                for (int j = 0; j < TAPS; j++) for (int i = 0; i < PIECE; i++) yr[i] += h[j] * re[i + j], yi[i] += h[j] * im[i + j];
                for (int i = 0; i < PIECE; i++) zr[i] = yr[i] * cs[i] - yi[i] * sn[i], zi[i] = yr[i] * sn[i] + yi[i] * cs[i];
                for (int n4 = 0; n4 < 4; n4++) {
                    double gr = line * cos(a->still[!own][p][n4][q]), gi = line * sin(a->still[!own][p][n4][q]);
                    if (own && c->fade_hz > 0) {
                        for (int w = 0; w < WAVES; w++) {
                            const wave *v = &a->fade[!own][p][n4][q][w];
                            const double f = TAU * fmod(v->hz * c->fade_hz / SITL_HZ * (double)s, 1) + v->turn;
                            gr += rest * cos(f), gi += rest * sin(f);
                        }
                    }
                    const double amp = size * strength(c, n4);
                    const float r = (float)(gr * amp), m = (float)(gi * amp);
                    const size_t to = (size_t)(s % RING);
                    float *ar = a->re[n4], *ai = a->im[n4];
                    if (to + PIECE <= RING) for (int i = 0; i < PIECE; i++) ar[to + i] += r * zr[i] - m * zi[i], ai[to + i] += r * zi[i] + m * zr[i];
                    else for (int i = 0; i < PIECE; i++) ar[(to + i) % RING] += r * zr[i] - m * zi[i], ai[(to + i) % RING] += r * zi[i] + m * zr[i];
                }
            }
        }
    }
}

void sitl_air_beacon(sitl_air *a, const sitl_cfg *c, double at) {
    if (!a->beacons || c->beacon <= -200 || fabs(c->vtx_khz - a->khz) >= 20e3) return;
    float (*x)[2] = a->beacon + a->beacon_next++ % a->beacons * 4 * BEACON;
    const double size = pow(10, c->beacon / 20);
    for (int n = 0; n < 4; n++) {
        const float g = (float)(size * strength(c, n)), cs = (float)cos(a->still[1][1][n][0]) * g, sn = (float)sin(a->still[1][1][n][0]) * g;
        for (int i = 0; i < 4 * BEACON; i++) {
            const uint64_t s = (uint64_t)at + (uint64_t)i;
            if (s < a->at) continue;
            a->re[n][s % RING] += x[i][0] * cs - x[i][1] * sn, a->im[n][s % RING] += x[i][0] * sn + x[i][1] * cs;
        }
    }
}

static void add_noise(sitl_air *a, float *to, double size) {
    const float *t = a->table + (int)(sim_uniform(&a->rng) * (TABLE - READY)), *u = a->table + TABLE / 2 + (int)(sim_uniform(&a->rng) * (TABLE - READY));
    const float g = (float)(size * sqrt(0.5)), h = sim_byte(&a->rng) & 1 ? g : -g;
    for (int i = 0; i < READY; i++) to[i] += g * t[i] + h * u[i];
}

static void make(sitl_air *a, const sitl_cfg *c) {
    const size_t at = (size_t)(a->at % RING); /* a whole number of READY */
    const double noise = sqrt(pow(10, c->floor / 10) / 2);
    int wifi = 0;
    if (c->wifi > -200) {
        while (a->at >= a->wifi_to) {
            const double on = 1000 + 20000 * sim_uniform(&a->rng), duty = c->wifi_duty < 0.99 ? c->wifi_duty : 0.99;
            a->wifi_from = a->wifi_to + (uint64_t)(on * (1 - duty) / duty * 2 * sim_uniform(&a->rng));
            a->wifi_to = a->wifi_from + (uint64_t)on;
        }
        wifi = a->at >= a->wifi_from;
    }
    for (int n = 0; n < 4; n++) {
        float *r = a->out[n][0], *m = a->out[n][1];
        memcpy(r, a->re[n] + at, sizeof a->out[n][0]), memcpy(m, a->im[n] + at, sizeof a->out[n][1]);
        memset(a->re[n] + at, 0, sizeof a->out[n][0]), memset(a->im[n] + at, 0, sizeof a->out[n][1]);
        add_noise(a, r, noise), add_noise(a, m, noise);
        if (wifi) {
            const double w = strength(c, n) * pow(10, c->wifi / 20) * sqrt(0.5);
            add_noise(a, r, w), add_noise(a, m, w);
        }
        if (c->dc != 0) for (int i = 0; i < READY; i++) r[i] += (float)(0.8 * c->dc * noise * sqrt(2)), m[i] -= (float)(0.6 * c->dc * noise * sqrt(2));
        if (c->cw > -200) {
            const double w = strength(c, n) * pow(10, c->cw / 20), hz = c->cw_khz * 1000 / SITL_HZ, turn = TAU * fmod(hz * (double)a->at, 1) + n;
            for (int i = 0; i < READY; i++) r[i] += (float)(w * cos(turn + TAU * hz * i)), m[i] += (float)(w * sin(turn + TAU * hz * i));
        }
    }
    a->at += READY;
    a->left = READY;
}

void sitl_air_take(sitl_air *a, const sitl_cfg *c, uint32_t n, const uint8_t steps[4], int sixteen, uint8_t (*out)[8]) {
    static float by[64];
    if (by[0] == 0) for (int k = 0; k < 64; k++) by[k] = (float)pow(10, -2.0 * k / 20);
    const float top = (float)c->clip;
    while (n) {
        if (!a->left) make(a, c);
        const uint32_t k = n < (uint32_t)a->left ? n : (uint32_t)a->left;
        const int from = READY - a->left;
        for (int x = 0; x < (sixteen ? 2 : 4); x++) {
            const float g = by[steps[x] & 63] / (sixteen ? 1.0f : 16.0f);
            for (int p = 0; p < 2; p++) {
                const float *s = a->out[x][p] + from;
                if (sixteen) {
                    for (uint32_t i = 0; i < k; i++) {
                        const float v = rintf(s[i] * g), f = 16 * top + 15;
                        const int16_t w = (int16_t)(v > f ? f : v < -f ? -f : v);
                        memcpy(out[i] + 4 * x + 2 * p, &w, 2);
                    }
                } else for (uint32_t i = 0; i < k; i++) {
                    const float v = floorf(s[i] * g);
                    out[i][2 * x + p] = (uint8_t)(int8_t)(v > top ? top : v < -top - 1 ? -top - 1 : v);
                }
            }
        }
        out += k, n -= k, a->left -= (int)k;
    }
}
