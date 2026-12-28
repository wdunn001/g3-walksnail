/*
 * avatar_sim.c: see avatar_sim.h. The numbers in brackets are sections of docs/avatar/PROTOCOL.md.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#include "avatar_sim.h"

#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define TAU 6.283185307179586477
enum { N = AR8030_LDPC_N, KD = AR8030_LDPC_K, Z = 96 };

static uint64_t next64(sim_rng *r) {
    uint64_t z = r->s += 0x9e3779b97f4a7c15ull;
    z = (z ^ z >> 30) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ z >> 27) * 0x94d049bb133111ebull;
    return z ^ z >> 31;
}
double sim_uniform(sim_rng *r) { return ((double)(next64(r) >> 11) + 0.5) / 9007199254740992.0; }
uint8_t sim_byte(sim_rng *r) { return (uint8_t)(next64(r) >> 33); }
double sim_gauss(sim_rng *r) {
    if (r->has) return r->has = 0, r->spare;
    const double a = sqrt(-2.0 * log(sim_uniform(r))), b = TAU * sim_uniform(r);
    r->spare = a * sin(b), r->has = 1;
    return a * cos(b);
}

void sim_fft(cpx *x, int n, int back) {
    static cpx w[2048];
    static int made;
    if (!made) for (int k = 0; k < 2048; k++) w[k] = cexp(-I * TAU * k / 2048.0);
    made = 1;
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { const cpx t = x[i]; x[i] = x[j], x[j] = t; }
    }
    for (int h = 1; h < n; h *= 2) {
        for (int g = 0; g < n; g += 2 * h) {
            for (int k = 0; k < h; k++) {
                const cpx t = w[k * (1024 / h)], b = x[g + k + h] * (back ? conj(t) : t), a = x[g + k];
                x[g + k] = a + b, x[g + k + h] = a - b;
            }
        }
    }
}

/* ---- the burst ---- */

static int mod(long a, int n) { const int m = (int)(a % n); return m < 0 ? m + n : m; }

typedef struct {
    int p[2047], a[2047], s[32767];
    int8_t is[2][AVATAR_SYMBOLS][1729];   /* [K + 864]: 0 data, 1 pilot of port 0, 2 of port 1, 3: K = 0 */
    int8_t value[2][AVATAR_SYMBOLS][1729];
} facts;

static const facts *facts_get(void) {
    static facts f;
    static int made;
    if (made) return &f;
    const char *p = "01011011110", *a = "11101101110"; /* (3) */
    for (int n = 0; n < 2047; n++) {
        f.p[n] = n < 11 ? p[n] - '0' : (f.p[n - 2] + f.p[n - 3] + f.p[n - 10] + f.p[n - 11]) % 2;
        f.a[n] = n < 11 ? a[n] - '0' : (f.a[n - 9] + f.a[n - 11]) % 2;
    }
    for (int n = 0; n < 32767; n++) f.s[n] = n < 15 ? 1 : (f.s[n - 14] + f.s[n - 15]) % 2; /* (9) */
    for (int two = 0; two < 2; two++) {
        for (int r = 0; r < AVATAR_SYMBOLS; r++) {
            const int pair = r / 2, residue = two ? (8 + 3 * pair) % 9 : (8 + 6 * r) % 9; /* (4.1) */
            double phase = two && r % 2 ? 1903 + floor(1364.0 * (pair - 1) / 3) - (pair % 3 == 1) : 1903 + floor(682.0 * r / 3); /* (4.2) */
            if (r >= 32) phase += 231;
            int m = 0;
            for (int k = -864; k <= 864; k++) {
                int is = 0;
                if (!k) is = 3;
                else if (mod(k, 9) == residue) {
                    f.value[two][r][k + 864] = f.p[mod((long)phase + m, 2047)] ? 1 : -1;
                    m++;
                    is = 1;
                    if (two) { /* (4.3) */
                        const int odd = k % 2 != 0, even_symbol_has = pair % 3 == 2 ? !odd : odd;
                        is = (r % 2 ? !even_symbol_has : even_symbol_has) ? 1 : 2;
                    }
                }
                f.is[two][r][k + 864] = (int8_t)is;
            }
            assert(m == 192);
        }
    }
    made = 1;
    return &f;
}

/* (6), with the size not scaled yet: a level by its bits, the first of them the most significant */
static int level(int bits_n, int v, int is_q) {
    if (is_q) v ^= 1 << (bits_n - 1);
    if (bits_n == 1) return v ? 1 : -1;
    if (bits_n == 2) return (int[4]){ -1, -3, 1, 3 }[v];
    return (int[8]){ -3, -1, -5, -7, 3, 1, 5, 7 }[v];
}
static cpx point(int m, const uint8_t *bit) {
    if (m == 1) return bit[0] ? 1 : -1;
    int i = 0, q = 0;
    for (int k = 0; k < m / 2; k++) i = i * 2 + bit[k], q = q * 2 + bit[m / 2 + k];
    return (level(m / 2, i, 0) + I * level(m / 2, q, 1)) / sqrt(m == 2 ? 2 : m == 4 ? 10 : 42);
}

static void block_tones(const sim_burst *b, int block, cpx *tone) {
    const facts *f = facts_get();
    const uint16_t *O = avatar_phy_get()->order;
    static _Thread_local uint8_t bit[AVATAR_BLOCK_TONES][6];
    const int m = avatar_mod_bits(b->mod);
    for (int w = 0; w < avatar_mod_words(b->mod); w++) {
        uint8_t info[KD], word[N];
        for (int k = 0; k < KD; k++) info[k] = (uint8_t)((b->data[block][w * 144 + k / 8] >> (7 - k % 8) & 1) ^ f->s[(5097 + 1152 * w + k) % 32767]);
        ar8030_ldpc_encode_word(info, word);
        for (int k = KD; k < N; k++) word[k] ^= 1u; /* (8) */
        for (int i = 0; i < N; i++) { /* (7) */
            const int u = N * w + i;
            const uint8_t v = word[O[i % 768] + 768 * (i / 768)];
            if (b->mod == AVATAR_BPSK2) {
                const int n = (int)(2593l * u % 9216), at = n / 768 * 1536 + 767 - n % 768;
                bit[at][0] = bit[at + 768][0] = v;
            } else {
                const int n = (int)(5185l * (u / m) % 18432);
                bit[n / 1536 * 1536 + 1535 - n % 1536][m - 1 - u % m] = v;
            }
        }
    }
    for (int t = 0; t < AVATAR_BLOCK_TONES; t++) tone[t] = point(m, bit[t]);
}

void sim_random(sim_burst *b, sim_rng *r) {
    for (int k = 0; k < AVATAR_BLOCKS; k++) for (int i = 0; i < AVATAR_BLOCK_BYTES_MAX; i++) b->data[k][i] = sim_byte(r);
}

void sim_send(const sim_burst *b, sim_rng *header, cpx *out[2]) {
    const facts *f = facts_get();
    static _Thread_local cpx data[AVATAR_SYMBOLS][1536], x[2048];
    const int two = b->ports == 2;
    for (int r = 0; r < 2; r++) { /* (15) */
        cpx v[384];
        for (int i = 0; i < 384; i++) v[i] = sim_byte(header) & 1 ? -1 : 1;
        for (int d = 0; d < 1536; d++) data[r][d] = v[d % 384];
    }
    for (int k = 0; k < 4; k++) block_tones(b, k, data[2 + 12 * k]);
    for (int port = 0; port < b->ports; port++) {
        /* (14) */
        memset(x, 0, 1024 * sizeof *x);
        for (int c = 0; c < 864; c++) {
            const int k = c < 432 ? c - 432 : c - 431, one = f->a[1876 - c] ^ (k < 0) ^ (k == 432);
            x[mod(k + 1, 1024)] = one ? -1 : 1;
        }
        sim_fft(x, 1024, 1);
        for (int i = 0; i < 4096; i++) out[port][i] = x[i % 1024] / sqrt(864);
        for (int r = 0; r < AVATAR_SYMBOLS; r++) {
            memset(x, 0, sizeof x);
            int d = 0;
            for (int k = -864; k <= 864; k++) {
                const int is = f->is[two][r][k + 864];
                if (is == 3) continue;
                if (is) {
                    if (is == port + 1) x[mod(k, 2048)] = f->value[two][r][k + 864];
                    continue;
                }
                cpx v = data[r][d];
                if (two) { /* (4.4) */
                    const cpx s0 = data[r - r % 2][d], s1 = data[r - r % 2 + 1][d];
                    v = r % 2 ? (port ? conj(s0) : -conj(s1)) : port ? s1 : s0;
                }
                d++;
                x[mod(k, 2048)] = f->a[mod(1758 + r % 32 - k, 2047)] ? -v : v; /* (5) */
            }
            assert(d == 1536);
            sim_fft(x, 2048, 1);
            for (int i = 0; i < 2304; i++) out[port][4096 + r * 2304 + i] = x[mod(i - 256, 2048)] / sqrt(1728);
        }
    }
}

/* ---- the path ---- */

enum { TAPS = 32, PHASES = 1024 };
static const double (*sinc_get(void))[TAPS] {
    static double t[PHASES + 1][TAPS];
    static int made;
    if (made) return (const double (*)[TAPS])t;
    for (int p = 0; p <= PHASES; p++) {
        for (int k = 0; k < TAPS; k++) {
            const double at = k - (TAPS / 2 - 1) - (double)p / PHASES, u = at / (TAPS / 2);
            /* Kaiser window, 6 */
            double i0 = 0, term = 1, top = 0, tt = 1;
            const double q = u * u >= 1 ? 0 : 6 * sqrt(1 - u * u);
            for (int j = 1; j < 30; j++) i0 += term, top += tt, term *= q * q / 4 / (j * j), tt *= 36.0 / 4 / (j * j);
            t[p][k] = (fabs(at) < 1e-9 ? 1 : sin(TAU / 2 * at) / (TAU / 2 * at)) * i0 / top;
        }
    }
    made = 1;
    return (const double (*)[TAPS])t;
}

void sim_path_plain(sim_path *p, double snr_db) {
    memset(p, 0, sizeof *p);
    p->snr_db = snr_db, p->level = 350, p->full = 2047, p->at = 3000, p->paths = 1;
    for (int a = 0; a < AVATAR_ANTS; a++) p->path[0].gain[a][0] = 1, p->path[0].gain[a][1] = I, p->loud[a] = 1;
}

void sim_receive(const sim_path *p, int ports, cpx *const in[2], sim_rng *r, int ants, avatar_ci16 *const *x, int n) {
    const double (*h)[TAPS] = sinc_get();
    /* a carrier has 2048 / 1728 of the power that noise of the same density has in all */
    const double noise = pow(10, -p->snr_db / 10) * 2048 / 1728, by = p->level / sqrt((1 + noise) / 2);
    double walk = 0;
    static _Thread_local cpx *turn;
    static _Thread_local int room;
    if (room < n) turn = realloc(turn, (size_t)n * sizeof *turn), room = n;
    for (int k = 0; k < n; k++) {
        if (p->phase_noise > 0) walk += p->phase_noise / 48 * sim_gauss(r);
        turn[k] = cexp(I * (TAU * p->carrier_hz / AVATAR_RATE_HZ * (k - p->at) + walk));
    }
    for (int a = 0; a < ants; a++) {
        for (int k = 0; k < n; k++) {
            cpx v = 0;
            for (int j = 0; j < p->paths; j++) {
                const double t = (k - p->at - p->part) * (1 + p->ppm * 1e-6) - p->path[j].delay;
                if (t < -TAPS || t > AVATAR_BURST + TAPS) continue;
                const int whole = (int)floor(t), ph = (int)((t - whole) * PHASES + 0.5);
                cpx sum[2] = { 0, 0 };
                for (int q = 0; q < ports; q++) {
                    for (int i = 0; i < TAPS; i++) {
                        const int at = whole + i - (TAPS / 2 - 1);
                        if (at >= 0 && at < AVATAR_BURST) sum[q] += in[q][at] * h[ph][i];
                    }
                }
                const cpx way = p->path[j].hz != 0 ? cexp(I * TAU * p->path[j].hz / AVATAR_RATE_HZ * (k - p->at)) : 1;
                v += (p->path[j].gain[a][0] * sum[0] + p->path[j].gain[a][1] * sum[1]) * way;
            }
            v = v * turn[k] / sqrt(ports) + sqrt(noise * p->loud[a] / 2) * (sim_gauss(r) + I * sim_gauss(r)) + p->dc * sqrt(noise) * (0.8 - 0.6 * I);
            const double re = rint(creal(v) * by), im = rint(cimag(v) * by), f = p->full;
            x[a][k] = (avatar_ci16){ (int16_t)(re > f ? f : re < -f ? -f : re), (int16_t)(im > f ? f : im < -f ? -f : im) };
        }
    }
}

/* ---- the floating-point receiver ---- */

static const uint8_t k_edge[][3] = { /* block row, block column, turn: IEEE 802.16e, rate 1/2 */
    { 0, 1, 94 }, { 0, 2, 73 }, { 0, 8, 55 }, { 0, 9, 83 }, { 0, 12, 7 }, { 0, 13, 0 }, { 1, 1, 27 }, { 1, 5, 22 }, { 1, 6, 79 }, { 1, 7, 9 }, { 1, 11, 12 },
    { 1, 13, 0 }, { 1, 14, 0 }, { 2, 3, 24 }, { 2, 4, 22 }, { 2, 5, 81 }, { 2, 7, 33 }, { 2, 11, 0 }, { 2, 14, 0 }, { 2, 15, 0 }, { 3, 0, 61 }, { 3, 2, 47 },
    { 3, 8, 65 }, { 3, 9, 25 }, { 3, 15, 0 }, { 3, 16, 0 }, { 4, 2, 39 }, { 4, 6, 84 }, { 4, 9, 41 }, { 4, 10, 72 }, { 4, 16, 0 }, { 4, 17, 0 }, { 5, 4, 46 },
    { 5, 5, 40 }, { 5, 7, 82 }, { 5, 11, 79 }, { 5, 12, 0 }, { 5, 17, 0 }, { 5, 18, 0 }, { 6, 2, 95 }, { 6, 3, 53 }, { 6, 9, 14 }, { 6, 10, 18 }, { 6, 18, 0 },
    { 6, 19, 0 }, { 7, 1, 11 }, { 7, 2, 73 }, { 7, 6, 2 }, { 7, 9, 47 }, { 7, 19, 0 }, { 7, 20, 0 }, { 8, 0, 12 }, { 8, 4, 83 }, { 8, 5, 24 }, { 8, 7, 43 },
    { 8, 11, 51 }, { 8, 20, 0 }, { 8, 21, 0 }, { 9, 5, 94 }, { 9, 7, 59 }, { 9, 10, 70 }, { 9, 11, 72 }, { 9, 21, 0 }, { 9, 22, 0 }, { 10, 2, 7 }, { 10, 3, 65 },
    { 10, 8, 39 }, { 10, 9, 49 }, { 10, 22, 0 }, { 10, 23, 0 }, { 11, 0, 43 }, { 11, 5, 66 }, { 11, 7, 41 }, { 11, 11, 26 }, { 11, 12, 7 }, { 11, 23, 0 },
};
enum { EDGES = sizeof k_edge / sizeof k_edge[0] };

/* llr > 0: a 0. The checks of block row 5 are odd. Returns the checks left. */
static int decode(double *llr, int sum_product, int passes, uint8_t *bits) {
    static _Thread_local double said[EDGES][Z];
    memset(said, 0, sizeof said);
    for (int pass = 0;; pass++) {
        int left = 0;
        for (int i = 0; i < N; i++) bits[i] = llr[i] < 0;
        for (int e = 0; e < EDGES;) {
            int end = e;
            uint8_t sum[Z] = { 0 };
            for (; end < EDGES && k_edge[end][0] == k_edge[e][0]; end++) for (int c = 0; c < Z; c++) sum[c] ^= bits[96 * k_edge[end][1] + (c + k_edge[end][2]) % 96];
            for (int c = 0; c < Z; c++) left += sum[c] != (k_edge[e][0] == 5);
            e = end;
        }
        if (!left || pass == passes) return left;
        for (int e = 0; e < EDGES;) {
            int end = e;
            while (end < EDGES && k_edge[end][0] == k_edge[e][0]) end++;
            for (int c = 0; c < Z; c++) {
                double in[8], m1 = 1e300, m2 = 1e300, sign = k_edge[e][0] == 5 ? -1 : 1, fwd[9], back[9];
                double *v[8];
                const int d = end - e;
                for (int j = 0; j < d; j++) {
                    v[j] = &llr[96 * k_edge[e + j][1] + (c + k_edge[e + j][2]) % 96];
                    in[j] = *v[j] - said[e + j][c];
                    const double a = fabs(in[j]);
                    if (a < m1) m2 = m1, m1 = a;
                    else if (a < m2) m2 = a;
                    if (in[j] < 0) sign = -sign;
                }
                if (sum_product) {
                    fwd[0] = back[d] = 1;
                    for (int j = 0; j < d; j++) fwd[j + 1] = fwd[j] * tanh(fabs(in[j]) / 2);
                    for (int j = d; j > 0; j--) back[j - 1] = back[j] * tanh(fabs(in[j - 1]) / 2);
                }
                for (int j = 0; j < d; j++) {
                    double m = 0.875 * (fabs(in[j]) == m1 ? m2 : m1);
                    if (sum_product) {
                        const double t = fwd[j] * back[j + 1];
                        m = t >= 1 - 1e-15 ? 35 : 2 * atanh(t);
                    }
                    said[e + j][c] = in[j] < 0 ? -sign * m : sign * m;
                    *v[j] = in[j] + said[e + j][c];
                }
            }
            e = end;
        }
    }
}

static double log_sum(double a, double b) { return a > b ? a + log1p(exp(b - a)) : b + log1p(exp(a - b)); }

/* A tone's soft bits: z = s + noise of power var */
static void soft_bits(int m, cpx z, double var, int exact, double *llr) {
    if (m == 1) { llr[0] = -4 * creal(z) / var; return; }
    const int per = m / 2;
    const double by = sqrt(m == 2 ? 2 : m == 4 ? 10 : 42);
    for (int q = 0; q < 2; q++) {
        double sum[3][2] = { { -1e300, -1e300 }, { -1e300, -1e300 }, { -1e300, -1e300 } };
        for (int v = 0; v < 1 << per; v++) {
            const double d = (q ? cimag(z) : creal(z)) - level(per, v, q) / by, like = -d * d / var;
            for (int k = 0; k < per; k++) {
                double *to = &sum[k][v >> (per - 1 - k) & 1];
                *to = exact ? log_sum(*to, like) : *to > like ? *to : like;
            }
        }
        for (int k = 0; k < per; k++) llr[q * per + k] = sum[k][0] - sum[k][1];
    }
}

int sim_float_receive(const sim_float *how, const sim_path *truth, const sim_burst *sent, int ants, const avatar_ci16 *const *x, int n, uint8_t good[AVATAR_BLOCKS][AVATAR_WORDS_MAX]) {
    const facts *f = facts_get();
    const uint16_t *O = avatar_phy_get()->order;
    static _Thread_local cpx row[AVATAR_ANTS][AVATAR_SYMBOLS][1729], h[2][AVATAR_ANTS][1729], v[2048];
    const int two = sent->ports == 2, per = sent->ports;
    double start = truth->at + truth->part, step = truth->carrier_hz / AVATAR_RATE_HZ, late = 0, rate = -truth->ppm * 1e-6 * AVATAR_SYM;
    if (how->know_time) step += truth->path[0].hz / AVATAR_RATE_HZ, late = -truth->ppm * 1e-6 * (AVATAR_START + AVATAR_CP);
    if (!how->know_time) {
        rate = 0;
        /* by the start signal alike to itself, near where it is; then by what it is */
        double best = 0;
        cpx turn = 0;
        int at = 0;
        for (int s = truth->at - 400; s < truth->at + 400; s += 16) {
            cpx c = 0;
            double e0 = 1e-9, e1 = 1e-9;
            for (int a = 0; a < ants; a++) {
                for (int k = 0; k < 3072; k++) {
                    const cpx p = x[a][s + k].i + I * x[a][s + k].q, q = x[a][s + k + 1024].i + I * x[a][s + k + 1024].q;
                    c += q * conj(p), e0 += creal(p * conj(p)), e1 += creal(q * conj(q));
                }
            }
            const double m = cabs(c) * cabs(c) / e0 / e1;
            if (m > best) best = m, turn = c, at = s;
        }
        step = carg(turn) / TAU / 1024;
        step += rint((truth->carrier_hz / AVATAR_RATE_HZ - step) * 1024) / 1024; /* which of the circles: told */
        double power[1024] = { 0 };
        for (int a = 0; a < ants; a++) {
            memset(v, 0, 1024 * sizeof *v);
            for (int k = 0; k < 3072; k++) v[k % 1024] += (x[a][at + 512 + k].i + I * x[a][at + 512 + k].q) * cexp(-I * TAU * step * k);
            sim_fft(v, 1024, 0);
            cpx g[1024] = { 0 };
            for (int c = 0; c < 864; c++) {
                const int k = c < 432 ? c - 432 : c - 431, one = f->a[1876 - c] ^ (k < 0) ^ (k == 432);
                g[mod(k, 1024)] = v[mod(k + 1, 1024)] * (one ? -1 : 1);
            }
            sim_fft(g, 1024, 1);
            for (int k = 0; k < 1024; k++) power[k] += creal(g[k] * conj(g[k]));
        }
        int top = 0;
        double mean = 0;
        for (int k = 0; k < 1024; k++) { mean += power[k] / 1024; if (power[k] > power[top]) top = k; }
        int first = top;
        for (int k = 1; k <= 192; k++) if (power[mod(top - k, 1024)] > power[top] / 16 && power[mod(top - k, 1024)] > 16 * mean) first = top - k;
        start = at - 512 + (first < 0 ? first + 1024 : first);
    }
    double phase = 0, was = 0, noise = 0;
    for (int r = 0; r < AVATAR_SYMBOLS; r++) {
        const double want = start + AVATAR_START + AVATAR_CP - AVATAR_EARLY + (double)r * AVATAR_SYM + late;
        const int window = (int)floor(want);
        phase += r ? step * (window - was) : step * (window - start);
        was = window;
        for (int a = 0; a < ants; a++) {
            for (int k = 0; k < 2048; k++) {
                const int at = window + k;
                v[k] = at < 0 || at >= n ? 0 : (x[a][at].i + I * x[a][at].q) * cexp(-I * TAU * (phase + step * k));
            }
            sim_fft(v, 2048, 0);
            for (int k = -864; k <= 864; k++) row[a][r][k + 864] = v[mod(k, 2048)] * cexp(I * TAU * k * (AVATAR_CENTRE + want - window) / 2048) / 2048;
        }
        late += rate;
        const int lag = 3 * per;
        if (!how->know_time && r >= lag) {
            cpx half[2] = { 0, 0 };
            for (int a = 0; a < ants; a++) {
                for (int k = 0; k < 1729; k++) {
                    if (f->is[two][r][k] == 1 || f->is[two][r][k] == 2)
                        half[k > 864] += row[a][r][k] * conj(row[a][r - lag][k]) * (f->value[two][r][k] * f->value[two][r - lag][k]);
                }
            }
            const double g = per == 2 ? 1.0 / 16 : 1.0 / 8;
            step += carg(half[0] + half[1]) / TAU / lag / AVATAR_SYM * g;
            rate -= carg(half[1] * conj(half[0])) / TAU * 2048 / 864 / lag * g;
        }
    }
    /* noise a tone: told, in the samples' units */
    {
        const double nn = pow(10, -truth->snr_db / 10) * 2048 / 1728, by = truth->level / sqrt((1 + nn) / 2);
        noise = nn * by * by / 2048 + 2.0 / 12 / 2048;
    }
    int right = 0;
    memset(good, 0, AVATAR_BLOCKS * AVATAR_WORDS_MAX);
    for (int block = 0; block < AVATAR_BLOCKS; block++) {
        const int m = avatar_mod_bits(sent->mod);
        static _Thread_local double soft[AVATAR_BLOCK_TONES][6];
        for (int k = 0; k < 12; k += per) {
            const int r = 2 + 12 * block + k, mid = how->still ? 2 + 12 * block + 6 : r;
            cpx w[2] = { 1, 1 };
            if (how->know_channel) {
                const double nn = pow(10, -truth->snr_db / 10) * 2048 / 1728, by = truth->level / sqrt((1 + nn) / 2) / sqrt(1728) / sqrt(per);
                const double t0 = 4096.0 + 2304.0 * (r + (per == 2 ? 0.5 : 0)) + 256 + 1024;
                for (int p = 0; p < per; p++) for (int a = 0; a < ants; a++) for (int c = -864; c <= 864; c++) {
                    cpx s = 0;
                    for (int j = 0; j < truth->paths; j++) {
                        s += truth->path[j].gain[a][p] * cexp(I * TAU * (-c * (truth->path[j].delay + AVATAR_EARLY - AVATAR_CENTRE) / 2048 + (truth->path[j].hz - truth->path[0].hz) / AVATAR_RATE_HZ * t0));
                    }
                    /* our turning began at `start` */
                    h[p][a][c + 864] = s * by;
                }
            } else {
                const int wide = how->wide ? 9 : 3;
                int first = mid / per - wide / 2;
                first = first < 0 ? 0 : first > 50 / per - wide ? 50 / per - wide : first;
                for (int p = 0; p < per; p++) for (int a = 0; a < ants; a++) {
                    cpx g[576] = { 0 };
                    for (int s = first * per; s < (first + wide) * per; s++) {
                        for (int j = 0; j < 576; j++) if (f->is[two][s][3 * j + 2] == p + 1) g[j] += row[a][s][3 * j + 2] * f->value[two][s][3 * j + 2] * (wide == 9 ? 1.0 / 3 : 1.0);
                    }
                    for (int i = 0; i < 1728; i++) {
                        cpx s = 0;
                        for (int t = 0; t < AVATAR_FIR_TAPS; t++) s += g[avatar_fir_first[i] + t] * avatar_fir[avatar_fir_row[i]][t] / 32768.0;
                        const int at = i < 864 ? i : i + 1;
                        if (how->nearest) s = g[at > 0 ? (at - 1) / 3 : 0];
                        h[p][a][at] = s;
                    }
                }
            }
            for (int s = 0; s < per; s++) {
                cpx c = 0;
                for (int a = 0; a < ants; a++) for (int i = 0; i < 1729; i++) {
                    const int is = f->is[two][r + s][i];
                    if (is == 1 || is == 2) c += row[a][r + s][i] * f->value[two][r + s][i] * conj(h[is - 1][a][i]);
                }
                w[s] = conj(c) / (cabs(c) + 1e-300);
            }
            int d = 0;
            for (int i = 0; i < 1729; i++) {
                if (f->is[two][r][i]) continue;
                cpx z[2] = { 0, 0 };
                double g = 1e-300;
                for (int a = 0; a < ants; a++) {
                    cpx y[2];
                    for (int s = 0; s < per; s++) y[s] = row[a][r + s][i] * w[s] * (f->a[mod(1758 + (r + s) % 32 - (i - 864), 2047)] ? -1 : 1) / sqrt(truth->loud[a]);
                    const double l = 1 / sqrt(truth->loud[a]);
                    const cpx h0 = h[0][a][i] * l, h1 = h[1][a][i] * l;
                    g += creal(h0 * conj(h0));
                    z[0] += y[0] * conj(h0);
                    if (per == 2) g += creal(h1 * conj(h1)), z[0] += h1 * conj(y[1]), z[1] += y[0] * conj(h1) - h0 * conj(y[1]);
                }
                for (int s = 0; s < per; s++) soft_bits(m, z[s] / g, noise / g, how->exact, soft[(k + s) * 1536 + d]);
                d++;
            }
        }
        for (int word = 0; word < avatar_mod_words(sent->mod); word++) {
            double llr[N];
            uint8_t bits[N];
            for (int i = 0; i < N; i++) {
                const int u = N * word + i, to = O[i % 768] + 768 * (i / 768);
                if (sent->mod == AVATAR_BPSK2) {
                    const int q = (int)(2593l * u % 9216), at = q / 768 * 1536 + 767 - q % 768;
                    llr[to] = soft[at][0] + soft[at + 768][0];
                } else {
                    const int q = (int)(5185l * (u / m) % 18432);
                    llr[to] = soft[q / 1536 * 1536 + 1535 - q % 1536][m - 1 - u % m];
                }
            }
            if (decode(llr, how->sum_product, how->passes, bits)) continue;
            int same = 1;
            for (int k = 0; k < KD; k++) same &= (bits[k] ^ f->s[(5097 + 1152 * word + k) % 32767]) == (sent->data[block][word * 144 + k / 8] >> (7 - k % 8) & 1);
            good[block][word] = (uint8_t)same;
            right += same;
        }
    }
    return right;
}
