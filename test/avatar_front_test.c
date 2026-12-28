/*
 * avatar_front_test.c: the DSP's tables (service/avatar_front.c) and the reference receiver as the DSP does it (service/avatar_rx.c, one antenna, soft values
 * of 8 bits) against bursts of the test's own, made from the rules of docs/avatar/PROTOCOL.md as they are written there. This file has its own sequences,
 * pilots, signs, points and its own places of the bits on air. Of the repository it uses the LDPC encoder and the list k_in_third, both of ar8030_ldpc.c, which the
 * document names as the facts; the receiver has them from avatar_code.c.
 *
 *   avatar_front_test              the checks
 *   avatar_front_test sweep [n]    code words lost by SNR, of n bursts, beside a receiver that knows the channel
 *
 * With -DAVATAR_FRONT_LIB the sender is a library for dsp/ceva/avatar_front.py, with the reference receiver to go through step by step.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "../service/ar8030_ldpc.c" /* for k_in_third */
#include "avatar_front.h"
#include "avatar_ldpc.h"
#include "avatar_rx.h"

#include <assert.h>
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef double complex cd;
enum { L = AR8030_LDPC_N, K = AR8030_LDPC_K, N = AVATAR_FFT, WORDS = 48, SAMPLES = AVATAR_SYMBOLS * AVATAR_SYM, BLOCK = AVATAR_BLOCK_SYMS };
#define PI 3.14159265358979323846

static uint64_t g_rnd = 1;
static uint64_t rnd64(void) {
    g_rnd ^= g_rnd << 13;
    g_rnd ^= g_rnd >> 7;
    g_rnd ^= g_rnd << 17;
    return g_rnd;
}
static double uniform(void) { return ((double)(rnd64() >> 11) + 1.0) / 9007199254740993.0; }
static cd gauss(void) { /* power 1 */
    const double r = sqrt(-log(uniform())), a = 2 * PI * uniform();
    return r * cos(a) + I * r * sin(a);
}

/* ---- the protocol, section by section */
static uint8_t g_p[2047], g_a[2047], g_s[32767];
static void sequences(void) { /* 3 */
    static const uint8_t p[11] = { 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0 }, a[11] = { 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0 };
    memcpy(g_p, p, 11), memcpy(g_a, a, 11);
    for (int n = 11; n < 2047; n++) g_p[n] = g_p[n - 2] ^ g_p[n - 3] ^ g_p[n - 10] ^ g_p[n - 11], g_a[n] = g_a[n - 9] ^ g_a[n - 11];
    for (int n = 0; n < 32767; n++) g_s[n] = n < 15 ? 1 : g_s[n - 14] ^ g_s[n - 15]; /* 9 */
}
static int mod(int a, int b) { return (a % b + b) % b; }
static int fdiv(int a, int b) { return (a - mod(a, b)) / b; }
static int is_pilot(int two, int r, int k) { return k && mod(k, 9) == (two ? 8 + 3 * (r / 2) : 8 + 6 * r) % 9; } /* 4.1 */
static int pilot(int two, int r, int m) { /* 4.2 */
    const int p = r / 2;
    int phase = two && r % 2 ? 1903 + fdiv(1364 * (p - 1), 3) - (p % 3 == 1) : 1903 + fdiv(682 * r, 3);
    if (r >= 32) phase += 231;
    return g_p[mod(phase + m, 2047)] ? 1 : -1;
}
static int pilot_port(int r, int k) { return (mod(k, 2) == (r / 2 % 3 == 2 ? 0 : 1)) == (r % 2 == 0) ? 0 : 1; } /* 4.3 */
static int sign(int r, int k) { return g_a[mod(1758 + r % 32 - k, 2047)] ? -1 : 1; } /* 5 */
/* 7: bit i of a block's code word: which symbol and data carrier, which bit of the tone; and which bit of the code it is */
typedef struct { int symbol, carrier, bit, code; } place;
static place place_of(int m, int word, int i) {
    const int u = 2304 * word + i, t = u / m, n = (int)(5185l * t % 18432);
    return (place){ n / 1536, 1535 - n % 1536, m - 1 - u % m, k_in_third[(383 + 239 * (i % 768)) % 768] + 768 * (i / 768) };
}
static cd point(int m, const uint8_t *b) { /* 6 */
    static const int k16[4] = { -1, -3, 1, 3 }, k64[8] = { -3, -1, -5, -7, 3, 1, 5, 7 };
    if (m == 2) return ((b[0] ? 1 : -1) + I * (b[1] ? -1 : 1)) / sqrt(2);
    if (m == 4) return (k16[b[0] << 1 | b[1]] + I * k16[!b[2] << 1 | b[3]]) / sqrt(10);
    return (k64[b[0] << 2 | b[1] << 1 | b[2]] + I * k64[!b[3] << 2 | b[4] << 1 | b[5]]) / sqrt(42);
}

static void fft(cd *x, int n, int inverse) {
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { const cd t = x[i]; x[i] = x[j], x[j] = t; }
    }
    for (int len = 2; len <= n; len *= 2) {
        const cd w = cexp((inverse ? 2 : -2) * PI * I / len);
        for (int i = 0; i < n; i += len) {
            cd v = 1;
            for (int j = 0; j < len / 2; j++, v *= w) {
                const cd a = x[i + j], b = x[i + j + len / 2] * v;
                x[i + j] = a + b, x[i + j + len / 2] = a - b;
            }
        }
    }
}

typedef struct {
    avatar_mod mod;
    int two;           /* two: 1: port 1 is off, 2: both are on, 3: port 0 is off */
    double snr_db, rms;     /* in the band in use; of the samples */
    double offset_hz;       /* what is left of it */
    double echo, delay;     /* a second path: how strong, samples behind the first (which `early` places), and how fast it turns against that, Hz */
    double doppler, early;
    double fade_db;         /* how much quieter the burst is at its end */
    uint64_t seed;
} burst_how;

static uint8_t g_code[AVATAR_BLOCKS][WORDS][L];
static cd g_sent[AVATAR_SYMBOLS][AVATAR_TONES + 1], g_h[AVATAR_SYMBOLS][2][AVATAR_TONES + 1]; /* values before ports and signs; the channels: K = -864.. */

static void burst(const burst_how *how, avatar_ci16 *samples) {
    static cd grid[AVATAR_SYMBOLS][2][AVATAR_TONES + 1];
    const int m = avatar_mod_bits(how->mod);
    sequences();
    g_rnd = how->seed * 0x9e3779b97f4a7c15ull + 1;
    memset(grid, 0, sizeof grid);
    for (int b = -1; b < AVATAR_BLOCKS; b++) {
        static uint8_t bit[BLOCK][AVATAR_DATA][6];
        for (int c = 0; b >= 0 && c < 8 * m; c++) {
            uint8_t info[K];
            for (int i = 0; i < K; i++) info[i] = rnd64() >> 40 & 1;
            ar8030_ldpc_encode_word(info, g_code[b][c]);
            avatar_ldpc_flip_bits(g_code[b][c]);
            for (int i = 0; i < L; i++) { /* 7 */
                const place at = place_of(m, c, i);
                bit[at.symbol][at.carrier][at.bit] = g_code[b][c][at.code];
            }
        }
        for (int s = 0; s < (b < 0 ? 2 : BLOCK); s++) {
            const int r = b < 0 ? s : 2 + BLOCK * b + s;
            for (int k = -864, d = 0, n = 0; k <= 864; k++) {
                if (!k) continue;
                if (is_pilot(how->two, r, k)) {
                    grid[r][how->two ? pilot_port(r, k) : 0][k + 864] = pilot(how->two, r, n++);
                    continue;
                }
                const cd v = b < 0 ? (rnd64() >> 40 & 1 ? 1 : -1) : point(m, bit[s][d]);
                d++;
                g_sent[r][k + 864] = v;
                if (!how->two) grid[r][0][k + 864] = v * sign(r, k);
            }
        }
    }
    for (int r = 0; r < AVATAR_SYMBOLS && how->two; r += 2) {
        for (int k = -864; k <= 864; k++) { /* 4.4 */
            if (!k || is_pilot(1, r, k)) continue;
            const cd s0 = g_sent[r][k + 864], s1 = g_sent[r + 1][k + 864];
            grid[r][0][k + 864] = s0 * sign(r, k), grid[r + 1][0][k + 864] = -conj(s1) * sign(r + 1, k);
            grid[r][1][k + 864] = s1 * sign(r, k), grid[r + 1][1][k + 864] = conj(s0) * sign(r + 1, k);
        }
    }
    const double tone = how->rms / sqrt(1728.0), noise = how->rms * pow(10, -how->snr_db / 20) * sqrt(2048.0 / 1728.0);
    const double phase = 2 * PI * uniform(), turn = 2 * PI * uniform();
    for (int r = 0; r < AVATAR_SYMBOLS; r++) {
        cd x[N] = { 0 };
        const double at = r * (double)AVATAR_SYM / 22.4e6, loud = pow(10, -how->fade_db * r / 49.0 / 20);
        for (int k = -864; k <= 864; k++) {
            for (int p = 0; p < 2; p++) {
                const int on = how->two == 2 || p == (how->two == 3);
                const double f = 2 * PI * k / N, side = p ? 0.8 : 1.0;
                const cd h = side * loud * cexp(I * (phase + 1.7 * p)) * cexp(-I * f * (how->early + 0.7 * p)) *
                             (1 + how->echo * cexp(I * (turn + 2.1 * p + 2 * PI * how->doppler * at)) * cexp(-I * f * how->delay));
                g_h[r][p][k + 864] = on ? h * tone : 0;
                if (on) x[mod(k, N)] += h * tone * grid[r][p][k + 864];
            }
        }
        fft(x, N, 1);
        for (int i = 0; i < AVATAR_SYM; i++) {
            const int n = r * AVATAR_SYM + i;
            const cd v = x[mod(i - AVATAR_CP, N)] * cexp(2 * PI * I * how->offset_hz * n / 22.4e6) + noise * gauss();
            samples[n] = (avatar_ci16){ (int16_t)fmax(-32768, fmin(32767, nearbyint(creal(v)))), (int16_t)fmax(-32768, fmin(32767, nearbyint(cimag(v)))) };
        }
    }
}

/* ---- the receiver. The bursts made here have no start signal: its place is empty, and the receiver is told where it is */
static avatar_ci16 g_air[AVATAR_BURST], *const g_samples = g_air + AVATAR_START; /* from the first symbol on */
static const avatar_ci16 *g_ants[1] = { g_air };
static avatar_burst g_rx;
static void rx_config(avatar_mod m, int ports) {
    memset(&g_rx, 0, sizeof g_rx);
    g_rx.cfg = avatar_config_usual(1);
    g_rx.cfg.mod = m, g_rx.cfg.ports = ports, g_rx.cfg.limit = AVATAR_FRONT_LIMIT;
}
static void rx_open(avatar_mod m, int ports) {
    rx_config(m, ports);
    g_rx.cfg.first = 2; /* the level is measured at the first block, since there is no start signal and some tests take the header away */
    avatar_lock_at(&g_rx, g_ants, AVATAR_BURST, 0);
    g_rx.cfg.first = 0;
}

#ifdef AVATAR_FRONT_LIB
void avatar_test_burst(int modulation, int two, double snr_db, double rms, double offset, double echo, double delay, double doppler, double fade_db, int seed) {
    const burst_how how = { (avatar_mod)modulation, two, snr_db, rms, offset, echo, delay, doppler, 2, fade_db, (uint64_t)seed };
    burst(&how, g_samples);
}
void avatar_test_code(uint8_t *out) { memcpy(out, g_code, sizeof g_code); }
avatar_ci16 *avatar_test_air(void) { return g_air; }
void avatar_test_open(int m, int ports) { rx_open((avatar_mod)m, ports); }
/* A signal of somebody else's: only its symbols first..end - 1 are there, and maybe a start signal. Says whether the channel is over 9 symbols, or -1 */
int avatar_test_open_file(int m, int ports, int first, int end, int start) {
    avatar_found at;
    rx_config((avatar_mod)m, ports);
    g_rx.cfg.first = first, g_rx.cfg.end = end;
    g_rx.cfg.wide = end - first > BLOCK; /* 9 pairs are longer than a block */
    if (!start) avatar_lock_at(&g_rx, g_ants, AVATAR_BURST, 0);
    else if (!avatar_find(g_ants, 1, AVATAR_BURST, 0, AVATAR_START, &at) || avatar_lock_on(&g_rx, g_ants, AVATAR_BURST, &at)) return -1;
    return g_rx.cfg.wide;
}
/* The reference's stages in its own order (avatar_receive_locked()), with what the DSP is told of each */
void avatar_test_lock(int32_t out[3]) { out[0] = g_rx.lock.up, out[1] = g_rx.lock.dc[0].i, out[2] = g_rx.lock.dc[0].q; }
int avatar_test_row(int r, avatar_row_plan *p) {
    avatar_burst was = g_rx;
    avatar_row_next(&was, r, p);
    avatar_row(&g_rx, g_ants, AVATAR_BURST, r);
    return p->window;
}
int avatar_test_layout(void) { return avatar_layout(&g_rx), g_rx.off; }
/* 1 if there are sums */
int avatar_test_follow(int r, avatar_ci32 half[2]) {
    avatar_pilots(&g_rx, r);
    if (r < avatar_follow_lag(&g_rx)) return 0;
    avatar_follow_sums(&g_rx, r, half);
    avatar_follow(&g_rx, r);
    return 1;
}
void avatar_test_channel(int r, int wide, avatar_ci32 sum[2], avatar_ci16 turn[2]) {
    g_rx.cfg.wide = wide;
    avatar_channel(&g_rx, r);
    for (int s = 0; s < g_rx.ports; s++) sum[s] = avatar_phase_sum(&g_rx, r + s), turn[s] = avatar_unit(avatar_angle(sum[s].i, sum[s].q));
    avatar_equalise(&g_rx, r);
}
void avatar_test_get(const void **row, const void **h, const void **soft, const void **gain) { *row = g_rx.row[0], *h = g_rx.h, *soft = g_rx.soft, *gain = g_rx.gain; }
void avatar_test_words(int m, int word, int16_t *llr) { avatar_word_soft(&g_rx, (avatar_mod)m, word, llr); }
/* All that is left to do in C; and a block of it: how many of its words are right */
void avatar_test_receive(void) { avatar_receive_locked(&g_rx, g_ants, AVATAR_BURST); }
int avatar_test_block(int b, uint8_t *data, int *turned) {
    int n = 0;
    for (int w = 0; w < avatar_mod_words(g_rx.cfg.mod); w++) n += (int)(g_rx.block[b].good >> w & 1u);
    memcpy(data, g_rx.block[b].data, (size_t)(144 * avatar_mod_words(g_rx.cfg.mod)));
    *turned = g_rx.block[b].turned;
    return n;
}
#else

static avatar_front_tables g_tables;
static int data_tone(int two, int r, int d) { /* a data carrier's place in a row */
    for (int k = -864;; k++) if (k && !is_pilot(two, r, k) && d-- == 0) return k + 864;
}

static void test_one_sequence(void) {
    sequences();
    for (int two = 0; two < 2; two++) {
        avatar_front_tables_make(&g_tables, AVATAR_QPSK, 1 + two);
        for (int r = 0; r < AVATAR_SYMBOLS; r++) {
            const uint32_t *row = g_tables.signs + 31 - r % 32;
            int m = 0;
            for (int k = -864; k <= 864; k++) {
                if (is_pilot(two, r, k)) assert((row[k + 864] ? -1 : 1) == -pilot(two, r, m++));
                else if (k) assert((row[k + 864] ? -1 : 1) == sign(r, k));
            }
            assert(m == 192);
        }
    }
}

/* The filter's tables do what avatar_channel()'s sums do, at every carrier */
static void test_filter(void) {
    avatar_front_tables_make(&g_tables, AVATAR_QPSK, 1);
    for (int i = 0; i < AVATAR_TONES; i++) {
        const int n = avatar_carrier(i) + 864;
        int32_t want[AVATAR_GRID] = { 0 }, got[AVATAR_GRID] = { 0 };
        for (int k = 0; k < AVATAR_FIR_TAPS; k++) want[avatar_fir_first[i] + k] = avatar_fir[avatar_fir_row[i]][k];
        if (n < AVATAR_FRONT_LOW) for (int j = 0; j < AVATAR_FRONT_EDGE_TAPS; j++) got[j] = g_tables.low[j][n].i;
        else if (n >= AVATAR_FRONT_HIGH_AT) for (int j = 0; j < AVATAR_FRONT_EDGE_TAPS; j++) got[559 + j] = g_tables.high[j][n - AVATAR_FRONT_HIGH_AT].i;
        else for (int k = 0; k < AVATAR_FIR_TAPS; k++) {
            const int at = n + 3 * (k - 6), j = (at - 1) / 3; /* pilot place j is at 3 j + 2, and what is held there one to either side */
            got[j] = g_tables.tap[k][n % 48].i;
        }
        assert(!memcmp(want, got, sizeof want));
    }
}

static void test_transform(void) {
    static const double k_rms[] = { 60, 600, 2800, 4000 };
    for (int n = 0; n < 4; n++) {
        avatar_ci16 x[N], y[N];
        cd z[N];
        double off = 0, all = 0;
        for (int i = 0; i < N; i++) {
            const cd v = k_rms[n] * gauss();
            x[i] = (avatar_ci16){ (int16_t)fmax(-16383, fmin(16383, creal(v))), (int16_t)fmax(-16383, fmin(16383, cimag(v))) };
            z[i] = x[i].i + I * x[i].q;
        }
        avatar_fft(x, y, N);
        fft(z, N, 0);
        for (int i = 0; i < N; i++) off += pow(cabs(y[i].i + I * y[i].q - z[i] / 256), 2), all += pow(cabs(z[i] / 256), 2);
        printf("transform, samples of %5.0f rms: error %.1f dB\n", k_rms[n], 10 * log10(off / all));
        assert(off / N < 2.2 * 2.2); /* what is rounded away does not depend on the level: about 1.8 units of a bin */
    }
    /* A tone at every bin comes out there */
    for (int k = 0; k < N; k += 37) {
        avatar_ci16 x[N], y[N];
        for (int i = 0; i < N; i++) x[i] = (avatar_ci16){ (int16_t)(3000 * cos(2 * PI * k * i / N)), (int16_t)(3000 * sin(2 * PI * k * i / N)) };
        avatar_fft(x, y, N);
        assert(abs(y[k].i - 24000) < 60 && abs(y[k].q) < 60);
    }
}

/* There is one window, avatar_row_next()'s, for the C receiver and for the DSP: it begins 48 samples before the symbol's own 2048 [3]. The tones from it are those
 * of the symbol itself, but for a delay of 32 samples, so that the filter's middle is at the usual delays */
static void test_window(void) {
    const burst_how how = { AVATAR_QAM64, 0, 60, 600, 0, 0.3, 9, 0, 0, 0, 30 };
    burst(&how, g_samples);
    rx_open(AVATAR_QAM64, 1);
    for (int r = 0; r < AVATAR_SYMBOLS; r++) {
        static avatar_burst was;
        avatar_row_plan p;
        avatar_ci16 v[N], bins[N];
        cd own[N];
        double off = 0, all = 0;
        was = g_rx;
        avatar_row_next(&was, r, &p);
        avatar_row(&g_rx, g_ants, AVATAR_BURST, r);
        assert(p.window == AVATAR_START + r * 2304 + 256 - 48 && g_rx.window == p.window);
        for (int i = 0; i < N; i++) {
            const avatar_ci16 x = g_air[p.window + i], own_x = g_samples[r * 2304 + 256 + i];
            v[i] = avatar_mulc((avatar_ci16){ (int16_t)(x.i * (1 << g_rx.lock.up)), (int16_t)(x.q * (1 << g_rx.lock.up)) }, avatar_turns_at(&p.carrier, i));
            own[i] = (own_x.i + I * own_x.q) * (1 << g_rx.lock.up) / 256.0;
        }
        avatar_fft(v, bins, N);
        fft(own, N, 0);
        for (int i = 0; i < AVATAR_TONES; i++) {
            const int k = avatar_carrier(i);
            const avatar_ci16 got = g_rx.row[0][r][i], again = avatar_mulc(bins[mod(k, N)], avatar_turns_at(&p.delay, k + 864));
            const cd want = own[mod(k, N)] * cexp(2 * PI * I * k * 32 / N);
            assert(got.i == again.i && got.q == again.q);
            off += pow(cabs(got.i + I * got.q - want), 2), all += pow(cabs(want), 2);
        }
        assert(off < all * 1e-3);
    }
}

/* Every one of a pair's bits by the rules above, and none twice */
static void test_cells(void) {
    static uint8_t seen[AVATAR_BLOCK_SYMS][AVATAR_FRONT_ROW][6];
    int turn[AR8030_LDPC_COLS];
    ar8030_ldpc_turns(AR8030_LDPC_R12, turn);
    for (int c = 0; c < AR8030_LDPC_COLS; c++) assert(avatar_front_turn[c] == turn[c]);
    for (int kind = AVATAR_QPSK; kind <= AVATAR_QAM64; kind++) {
        const int m = avatar_mod_bits((avatar_mod)kind), pairs = avatar_front_pairs((avatar_mod)kind);
        assert(pairs == 4 * m);
        for (int two = 0; two < 2; two++) {
            avatar_front_tables_make(&g_tables, (avatar_mod)kind, 1 + two);
            memset(seen, 0, sizeof seen);
            for (int w = 0; w < 2 * pairs; w++) {
                for (int i = 0; i < L; i++) {
                    const place at = place_of(m, w, i);
                    const int col = at.code / 96, to = 96 * col + mod(at.code - turn[col], 96);
                    const uint32_t c = g_tables.cells[w % pairs][to / 32 * 16 + to % 16] >> to % 32 / 16 * 16 & 0xffffu;
                    /* The pair's first word is six symbols on from where the cell says if bit 15 is set, and the second one is not */
                    const int s = (int)((c & 0x3fffu) / AVATAR_FRONT_ROW) + ((c >> 15 != 0) != (w >= pairs) ? 6 : 0), n = (int)((c & 0x3fffu) % AVATAR_FRONT_ROW);
                    const int bit = (int)(g_tables.kind[to] / (6 * AVATAR_FRONT_ROW * 4)) + (c & 0x4000u ? m / 2 : 0);
                    assert(s == at.symbol && n == data_tone(two, 2 + s, at.carrier) && bit == at.bit);
                    assert(!seen[s][n][bit]++);
                }
            }
        }
    }
}

/* Code words lost of the burst in g_samples */
static int g_corrected; /* bits that the decoder had to turn over */
static int receive(avatar_mod m, int two) {
    int lost = 0;
    g_corrected = 0;
    rx_open(m, two ? 2 : 1);
    avatar_receive_locked(&g_rx, g_ants, AVATAR_BURST);
    for (int b = 0; b < AVATAR_BLOCKS; b++) {
        const avatar_block *o = &g_rx.block[b];
        g_corrected += o->turned;
        for (int w = 0; w < avatar_mod_words(m); w++) {
            int same = 1;
            for (int i = 0; i < K; i++) same &= (o->data[144 * w + i / 8] >> (7 - i % 8) & 1) == (g_code[b][w][i] ^ g_s[(5097 + 1152 * w + i) % 32767]);
            assert(same || !(o->good >> w & 1u)); /* never the wrong word */
            lost += !(o->good >> w & 1u);
        }
    }
    return lost;
}

/* The same with the channel as it is, and nothing rounded: the best that this decoder can do */
static int receive_knowing(const burst_how *how) {
    int lost = 0;
    const int m = avatar_mod_bits(how->mod), pairs = avatar_front_pairs(how->mod), q0 = m / 2;
    static double soft[BLOCK][AVATAR_DATA][6];
    static const double k_rms[4] = { 0, 56, 80, 100 }, k_unit[4] = { 0, 0.70710678, 0.31622777, 0.15430335 };
    for (int r = 2; r < AVATAR_SYMBOLS; r++) {
        const int s = (r - 2) % BLOCK;
        {
            cd y[2][N];
            const int first = how->two ? r & ~1 : r;
            for (int i = 0; i <= (how->two != 0); i++) {
                for (int j = 0; j < N; j++) {
                    const int n = (first + i) * AVATAR_SYM + AVATAR_CP + j;
                    y[i][j] = (g_samples[n].i + I * g_samples[n].q) * cexp(-2 * PI * I * how->offset_hz * n / 22.4e6);
                }
                fft(y[i], N, 0);
            }
            double mean = 0;
            for (int k = 0; k <= 1728; k++) mean += (pow(cabs(g_h[r][0][k]), 2) + (how->two ? pow(cabs(g_h[r][1][k]), 2) : 0)) / 1729;
            for (int d = 0; d < AVATAR_DATA; d++) {
                const int i = data_tone(how->two != 0, r, d), k = i - 864, bin = mod(k, N);
                const cd h0 = g_h[r][0][i], h1 = how->two ? g_h[r][1][i] : 0, y0 = y[0][bin] / N * sign(first, k);
                cd z = y0 * conj(h0);
                if (how->two) {
                    const cd y1 = y[1][bin] / N * sign(first + 1, k);
                    z = r & 1 ? y0 * conj(h1) - h0 * conj(y1) : y0 * conj(h0) + h1 * conj(y1);
                }
                const double by = k_rms[q0] / mean, a = k_unit[q0] * by * (pow(cabs(h0), 2) + pow(cabs(h1), 2)), v[2] = { -creal(z) * by, cimag(z) * by };
                for (int q = 0; q < 2; q++) {
                    double *to = soft[s][d] + q * m / 2;
                    to[0] = v[q];
                    if (m == 4) to[1] = 2 * a - fabs(v[q]);
                    if (m == 6) to[1] = 4 * a - fabs(v[q]), to[2] = 2 * a - fabs(to[1]);
                }
            }
        }
        for (int c = 0; c < 2 * pairs && s == BLOCK - 1; c++) {
            int16_t llr[L];
            uint8_t bits[L];
            for (int i = 0; i < L; i++) {
                const place at = place_of(m, c, i);
                llr[at.code] = (int16_t)fmax(-127, fmin(127, nearbyint(soft[at.symbol][at.carrier][at.bit])));
            }
            lost += avatar_ldpc_decode_word(llr, 12, bits, NULL) != 0;
        }
    }
    return lost;
}

static void test_bursts(void) {
    static const burst_how k_how[] = {
        /* mod, two, SNR, rms, offset, echo, delay, doppler, early, fade, seed */
        { AVATAR_QPSK, 0, 40, 600, 0, 0, 0, 0, 0, 0, 1 },        { AVATAR_QAM16, 0, 40, 600, 0, 0, 0, 0, 0, 0, 2 },
        { AVATAR_QAM64, 0, 40, 600, 0, 0, 0, 0, 0, 0, 3 },       { AVATAR_QPSK, 1, 40, 600, 0, 0, 0, 0, 0, 0, 4 },
        { AVATAR_QAM16, 1, 40, 600, 0, 0, 0, 0, 0, 0, 5 },       { AVATAR_QAM64, 1, 40, 600, 0, 0, 0, 0, 0, 0, 6 },
        { AVATAR_QPSK, 2, 40, 600, 0, 0, 0, 0, 0, 0, 7 },        { AVATAR_QAM16, 2, 40, 600, 0, 0, 0, 0, 0, 0, 8 },
        { AVATAR_QAM64, 2, 40, 600, 0, 0, 0, 0, 0, 0, 9 },
        /* an echo that moves, an offset, a fade (the SNR is the burst's beginning's); loud and soft ones */
        { AVATAR_QPSK, 0, 14, 3000, 300, 0.6, 12, 300, 3, 9, 10 },  { AVATAR_QAM16, 0, 14, 200, -300, 0.4, 9, 200, -3, 6, 11 },
        { AVATAR_QAM64, 0, 21, 900, 150, 0.3, 9, 100, 3, 3, 12 },  { AVATAR_QPSK, 1, 14, 3000, 300, 0.6, 12, 300, 3, 9, 13 },
        { AVATAR_QPSK, 2, 12, 1500, -300, 0.6, 12, 300, 3, 9, 14 }, { AVATAR_QAM16, 2, 14, 900, 200, 0.4, 9, 200, -3, 6, 15 },
        { AVATAR_QAM64, 2, 19, 900, 100, 0.3, 9, 100, 3, 3, 16 },
        { AVATAR_QPSK, 3, 20, 600, 100, 0.3, 9, 100, 2, 3, 18 },
        { AVATAR_QPSK, 0, 6, 300, 0, 0, 0, 0, 0, -12, 17 }, /* four times as loud at its end */
    };
    for (size_t n = 0; n < sizeof k_how / sizeof k_how[0]; n++) {
        const burst_how *h = k_how + n;
        burst(h, g_samples);
        const int lost = receive(h->mod, h->two), corrected = g_corrected, best = receive_knowing(h), words = 4 * avatar_mod_words(h->mod);
        printf("%d bits a tone, %s, %4.1f dB: %d of %d words lost, %d knowing the channel, %d bits corrected\n", avatar_mod_bits(h->mod),
               h->two == 0 ? "one port" : h->two & 1 ? "two ports, one silent" : "two ports", h->snr_db, lost, words, best, corrected);
        assert(!best && !lost);
        assert(corrected == 0 || h->snr_db < 40); /* the decoder hides what is wrong with a clean signal */
    }
}

/* A fade that takes 13 dB with the echo's help, so the burst's end is close to what the code needs: 24 bursts of it, none with a loss */
static void test_deep_fade(void) {
    int lost = 0, best = 0;
    for (int seed = 100; seed < 124; seed++) {
        const burst_how how = { AVATAR_QPSK, 1, 14, 3000, 300, 0.6, 12, 300, 3, 9, (uint64_t)seed };
        burst(&how, g_samples);
        lost += receive(how.mod, how.two), best += receive_knowing(&how);
    }
    printf("2 bits a tone, two ports, one silent, 14 dB and a deep fade: %d of 1536 words lost, %d knowing the channel\n", lost, best);
    assert(!best && !lost);
}

static void noise(int from, int to) {
    for (int i = from; i < to; i++) g_samples[i] = (avatar_ci16){ (int16_t)(600 * creal(gauss())), (int16_t)(600 * cimag(gauss())) };
}

/* A symbol that is not there, or is another signal's */
static void test_hole(void) {
    for (int empty = 0; empty < 2; empty++) {
        const burst_how how = { AVATAR_QPSK, 0, 15, 600, 100, 0.3, 9, 100, 0, 0, 20 };
        burst(&how, g_samples);
        if (empty) memset(g_samples + 20 * AVATAR_SYM, 0, AVATAR_SYM * sizeof *g_samples);
        else noise(20 * AVATAR_SYM, 21 * AVATAR_SYM);
        assert(!receive(AVATAR_QPSK, 0));
    }
}

/* Noise, or nothing at all, after the header: no word is right. Soft values that are all 0 satisfy every check of the plain code, so who takes the words
 * has to look at the signal too, as avatar_decode() does */
static void test_nothing_there(void) {
    const burst_how how = { AVATAR_QPSK, 0, 15, 600, 0, 0, 0, 0, 0, 0, 21 };
    const int16_t llr[L] = { 0 };
    uint8_t bits[L];
    burst(&how, g_samples);
    noise(2 * AVATAR_SYM, SAMPLES);
    assert(receive(AVATAR_QPSK, 0) == 64);
    memset(g_samples + 2 * AVATAR_SYM, 0, (SAMPLES - 2 * AVATAR_SYM) * sizeof *g_samples);
    assert(receive(AVATAR_QPSK, 0) == 64);
    assert(avatar_ldpc_decode_word(llr, 1, bits, NULL) == 0);
}

/* A header that is empty, or another signal's in one or both of its symbols */
static void test_no_header(void) {
    for (int two = 0; two < 2; two++) {
        for (int bad = 0; bad < 4; bad++) {
            const burst_how how = { AVATAR_QPSK, 2 * two, 15, 600, 100, 0.3, 9, 100, 0, 0, 22 };
            burst(&how, g_samples);
            if (bad == 0) memset(g_samples, 0, 2 * AVATAR_SYM * sizeof *g_samples);
            for (int r = 0; r < 2; r++) if (bad >> r & 1) noise(r * AVATAR_SYM, (r + 1) * AVATAR_SYM);
            const int lost = receive(AVATAR_QPSK, 2 * two);
            printf("header %s, %d ports: %d words lost\n", bad == 0 ? "empty" : bad == 1 ? "bad, good" : bad == 2 ? "good, bad" : "bad", 1 + two, lost);
            assert(!lost);
        }
    }
}

static void sweep(int bursts) {
    static const double k_from[AVATAR_MODS] = { 0, 0, 0.0, 6.0, 12.0 };
    for (int two = 0; two < 3; two++) {
        for (int m = AVATAR_QPSK; m <= AVATAR_QAM64; m++) {
            for (int step = 0; step < 9; step++) {
                burst_how how = { (avatar_mod)m, two, k_from[m] + 0.5 * step - (two == 2 ? 2 : 0), 600, 200, 0.3, 9, 100, 2, 0, 0 };
                int lost = 0, best = 0;
                for (int n = 0; n < bursts; n++) {
                    how.seed = (uint64_t)(100 + n);
                    burst(&how, g_samples);
                    lost += receive((avatar_mod)m, two), best += receive_knowing(&how);
                }
                const double words = 4.0 * avatar_mod_words((avatar_mod)m) * bursts;
                printf("%d bits, layout %d, %5.1f dB: words lost %.4f, knowing the channel %.4f\n", avatar_mod_bits((avatar_mod)m), two, how.snr_db, lost / words, best / words);
                fflush(stdout);
            }
        }
    }
}

int main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "sweep")) return sweep(argc > 2 ? atoi(argv[2]) : 4), 0;
    test_one_sequence();
    test_filter();
    test_transform();
    test_window();
    test_cells();
    test_bursts();
    test_deep_fade();
    test_hole();
    test_nothing_there();
    test_no_header();
    printf("avatar_front_test: ok\n");
    return 0;
}
#endif
