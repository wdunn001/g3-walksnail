/*
 * avatar_ldpc_test.c: the Walksnail Avatar's LDPC code, 802.16e rate 1/2 with the checks of block row 5 inverted, through the
 * decoder for the plain code.
 *
 * The code words come from an encoder of the test's own: its own copy of the matrix as a list of edges, the parity half inverted by
 * elimination, the inverted checks as the right-hand side. It shares nothing with service/ar8030_ldpc.c.
 *
 * avatar_ldpc_test [words a noise level]: more words give better statistics.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_ldpc.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { Z = 96, N = AR8030_LDPC_N, K = AR8030_LDPC_K, M = N - K, L = M / 64, INVERTED = 5, PASSES = 12 };

/* {block row, block column, turn}, IEEE 802.16e rate 1/2, z = 96 */
static const uint8_t k_edge[][3] = {
    { 0, 1, 94 }, { 0, 2, 73 }, { 0, 8, 55 }, { 0, 9, 83 }, { 0, 12, 7 }, { 0, 13, 0 },
    { 1, 1, 27 }, { 1, 5, 22 }, { 1, 6, 79 }, { 1, 7, 9 }, { 1, 11, 12 }, { 1, 13, 0 }, { 1, 14, 0 },
    { 2, 3, 24 }, { 2, 4, 22 }, { 2, 5, 81 }, { 2, 7, 33 }, { 2, 11, 0 }, { 2, 14, 0 }, { 2, 15, 0 },
    { 3, 0, 61 }, { 3, 2, 47 }, { 3, 8, 65 }, { 3, 9, 25 }, { 3, 15, 0 }, { 3, 16, 0 },
    { 4, 2, 39 }, { 4, 6, 84 }, { 4, 9, 41 }, { 4, 10, 72 }, { 4, 16, 0 }, { 4, 17, 0 },
    { 5, 4, 46 }, { 5, 5, 40 }, { 5, 7, 82 }, { 5, 11, 79 }, { 5, 12, 0 }, { 5, 17, 0 }, { 5, 18, 0 },
    { 6, 2, 95 }, { 6, 3, 53 }, { 6, 9, 14 }, { 6, 10, 18 }, { 6, 18, 0 }, { 6, 19, 0 },
    { 7, 1, 11 }, { 7, 2, 73 }, { 7, 6, 2 }, { 7, 9, 47 }, { 7, 19, 0 }, { 7, 20, 0 },
    { 8, 0, 12 }, { 8, 4, 83 }, { 8, 5, 24 }, { 8, 7, 43 }, { 8, 11, 51 }, { 8, 20, 0 }, { 8, 21, 0 },
    { 9, 5, 94 }, { 9, 7, 59 }, { 9, 10, 70 }, { 9, 11, 72 }, { 9, 21, 0 }, { 9, 22, 0 },
    { 10, 2, 7 }, { 10, 3, 65 }, { 10, 8, 39 }, { 10, 9, 49 }, { 10, 22, 0 }, { 10, 23, 0 },
    { 11, 0, 43 }, { 11, 5, 66 }, { 11, 7, 41 }, { 11, 11, 26 }, { 11, 12, 7 }, { 11, 23, 0 },
};
enum { EDGES = sizeof k_edge / sizeof k_edge[0] };

static uint64_t g_half[M][2 * L]; /* the parity half, and beside it its inverse */

static void sums(const uint8_t *word, int cols, uint8_t sum[M]) {
    memset(sum, 0, M);
    for (int e = 0; e < EDGES; e++) {
        if (k_edge[e][1] >= cols) continue;
        for (int i = 0; i < Z; i++) sum[k_edge[e][0] * Z + i] ^= word[k_edge[e][1] * Z + (i + k_edge[e][2]) % Z];
    }
}

static void invert_parity_half(void) {
    for (int e = 0; e < EDGES; e++) {
        for (int i = 0; i < Z && k_edge[e][1] >= 12; i++) {
            const int at = (k_edge[e][1] - 12) * Z + (i + k_edge[e][2]) % Z;
            g_half[k_edge[e][0] * Z + i][at / 64] ^= 1ull << at % 64;
        }
    }
    for (int r = 0; r < M; r++) g_half[r][L + r / 64] |= 1ull << r % 64;
    for (int c = 0; c < M; c++) {
        int p = c;
        while (p < M && !(g_half[p][c / 64] >> c % 64 & 1u)) p++;
        assert(p < M); /* it can be inverted: every target has exactly one parity half to given data */
        for (int j = 0; j < 2 * L && p != c; j++) {
            const uint64_t t = g_half[p][j];
            g_half[p][j] = g_half[c][j];
            g_half[c][j] = t;
        }
        for (int r = 0; r < M; r++) {
            if (r == c || !(g_half[r][c / 64] >> c % 64 & 1u)) continue;
            for (int j = 0; j < 2 * L; j++) g_half[r][j] ^= g_half[c][j];
        }
    }
}

/* word[0..K) to a code word whose checks in block row `row` are odd; -1: the plain code */
static void encode(uint8_t word[N], int row) {
    uint8_t sum[M];
    uint64_t want[L] = { 0 };
    sums(word, 12, sum);
    for (int i = 0; i < M; i++) want[i / 64] |= (uint64_t)(sum[i] ^ (i / Z == row)) << i % 64;
    for (int i = 0; i < M; i++) {
        uint64_t x = 0;
        for (int j = 0; j < L; j++) x ^= g_half[i][L + j] & want[j];
        word[K + i] = (uint8_t)(__builtin_popcountll(x) & 1);
    }
}

static uint64_t g_rnd = 0x9e3779b97f4a7c15ull;
static uint64_t rnd64(void) {
    g_rnd ^= g_rnd << 13;
    g_rnd ^= g_rnd >> 7;
    g_rnd ^= g_rnd << 17;
    return g_rnd;
}
static double gauss(void) {
    const double u = ((double)(rnd64() >> 11) + 1.0) / 9007199254740993.0, v = (double)(rnd64() >> 11) / 9007199254740992.0;
    return sqrt(-2.0 * log(u)) * cos(6.283185307179586 * v);
}

static void random_word(uint8_t word[N], int row) {
    for (int i = 0; i < K; i++) word[i] = (uint8_t)(rnd64() >> 40 & 1u);
    encode(word, row);
}

static void receive(const uint8_t word[N], double sigma, int16_t llr[N]) {
    for (int i = 0; i < N; i++) {
        const double v = 40.0 * ((word[i] ? -1.0 : 1.0) + sigma * gauss());
        llr[i] = (int16_t)lrint(v > 127.0 ? 127.0 : v < -127.0 ? -127.0 : v);
    }
}

static void test_encoder(void) {
    uint8_t word[N], other[N], sum[M];
    for (int n = 0; n < 50; n++) {
        random_word(word, -1);
        sums(word, 24, sum);
        for (int i = 0; i < M; i++) assert(sum[i] == 0);
        ar8030_ldpc_encode_word(word, other); /* the plain code is the service's */
        assert(memcmp(word, other, N) == 0);
        random_word(word, INVERTED);
        sums(word, 24, sum);
        for (int i = 0; i < M; i++) assert(sum[i] == (i / Z == INVERTED));
        assert(ar8030_ldpc_syndrome(word, NULL, NULL) == Z);
    }
}

/* The fixed word: with data 0 there is one, and it is what avatar_ldpc.h turns over */
static void test_fixed_word(void) {
    uint8_t word[N] = { 0 }, flipped[N] = { 0 }, a[N], b[N];
    encode(word, INVERTED);
    avatar_ldpc_flip_bits(flipped);
    assert(memcmp(word, flipped, N) == 0);
    for (int i = 0; i < N; i++) assert(word[i] == (i >= K));
    for (int n = 0; n < 50; n++) {
        random_word(a, INVERTED);
        memcpy(b, a, N);
        encode(b, -1);
        avatar_ldpc_flip_bits(a);
        assert(memcmp(a, b, N) == 0);
    }
}

static void test_soft(void) {
    int16_t llr[N] = { 0 };
    llr[0] = 7, llr[K - 1] = -7, llr[K] = 7, llr[K + 1] = INT16_MIN, llr[N - 1] = -7;
    avatar_ldpc_flip_soft(llr);
    assert(llr[0] == 7 && llr[K - 1] == -7 && llr[K] == -7 && llr[K + 1] == INT16_MAX && llr[N - 1] == 7);
}

static void test_other_code_is_refused(void) {
    uint8_t word[N], bits[N];
    int16_t llr[N];
    int n = 0;
    random_word(word, INVERTED);
    receive(word, 0.0, llr);
    assert(ar8030_ldpc_decode_word(llr, NULL, PASSES, bits, NULL) != 0); /* without the flips */
    assert(avatar_ldpc_decode_word(llr, PASSES, bits, &n) == 0 && n == 0 && memcmp(bits, word, N) == 0);
    random_word(word, -1);
    receive(word, 0.0, llr);
    assert(avatar_ldpc_decode_word(llr, PASSES, bits, NULL) != 0); /* a word of the plain code */
}

typedef struct {
    int lost, silent, most;
    double passes;
} tally;

/* The passes it took: the fewest that leave no check failing */
static int decode(int how, const int16_t llr[N], const uint8_t target[M], uint8_t bits[N], int *left) {
    for (int n = 1;; n++) {
        *left = how == 1 ? avatar_ldpc_decode_word(llr, n, bits, NULL) : ar8030_ldpc_decode_word(llr, how ? target : NULL, n, bits, NULL);
        if (n == 1 && !*left) {
            int wrong = 0;
            for (int i = 0; i < N; i++) wrong += bits[i] != (llr[i] < 0);
            if (!wrong) return 0;
        }
        if (!*left || n == PASSES) return n;
    }
}

/* The plain code, the inverted one through the flips, and that with its target given to the C decoder, as many words each */
static void test_noise(int words) {
    static const double k_db[] = { 1.25, 1.5, 1.75, 2.0, 2.5, 3.0, 4.0, 6.0 };
    uint8_t target[M];
    for (int i = 0; i < M; i++) target[i] = i / Z == INVERTED;
    printf("Eb/N0 dB; per code: words lost of %d, wrong but passing, mean passes, most (limit %d)\n", words, PASSES);
    for (size_t d = 0; d < sizeof k_db / sizeof k_db[0]; d++) {
        const double sigma = pow(10.0, -k_db[d] / 20.0); /* rate 1/2 */
        tally t[3] = { { 0 } };
        for (int n = 0; n < words; n++) {
            uint8_t word[N], bits[N];
            int16_t llr[N];
            int left;
            for (int how = 0; how < 3; how++) {
                if (how < 2) { /* the target gets what the flips got */
                    random_word(word, how ? INVERTED : -1);
                    receive(word, sigma, llr);
                }
                const int took = decode(how, llr, target, bits, &left), wrong = memcmp(bits, word, N) != 0;
                t[how].lost += left != 0;
                t[how].silent += wrong && !left;
                t[how].passes += took;
                t[how].most = took > t[how].most ? took : t[how].most;
            }
        }
        printf("%5.2f", k_db[d]);
        for (int how = 0; how < 3; how++) {
            printf("  %s %5d %d %6.3f %2d", how == 0 ? "plain" : how == 1 ? "flips" : "target", t[how].lost, t[how].silent, t[how].passes / words, t[how].most);
            assert(t[how].silent == 0);
            assert(k_db[d] < 3.0 || t[how].lost == 0);
            assert(fabs(t[how].passes - t[0].passes) / words < 0.35);
        }
        printf("\n");
    }
}

/* Flips change nothing but signs: the plain word with the mirrored noise takes the same way, bit for bit */
static void test_same_way(void) {
    uint8_t plain[N], inverted[N], a[N], b[N];
    int16_t x[N], y[N];
    for (int n = 0; n < 60; n++) {
        random_word(plain, -1);
        memcpy(inverted, plain, N);
        encode(inverted, INVERTED);
        receive(plain, 0.85, x);
        for (int i = 0; i < N; i++) y[i] = plain[i] == inverted[i] ? x[i] : (int16_t)-x[i];
        for (int passes = 1; passes <= PASSES; passes += 3) {
            const int left = ar8030_ldpc_decode_word(x, NULL, passes, a, NULL);
            assert(avatar_ldpc_decode_word(y, passes, b, NULL) == left);
            for (int i = 0; i < N; i++) assert((a[i] ^ b[i]) == (plain[i] ^ inverted[i]));
        }
    }
}

int main(int argc, char **argv) {
    invert_parity_half();
    test_encoder();
    test_fixed_word();
    test_soft();
    test_other_code_is_refused();
    test_same_way();
    test_noise(argc > 1 ? atoi(argv[1]) : 100);
    printf("avatar_ldpc_test: ok\n");
    return 0;
}
