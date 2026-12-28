/*
 * ar8030_ldpc_test.c: the LDPC code, the scrambling and the interleaver of service/ar8030_ldpc.c. These are the tests of the fpvOS mod's
 * ar8030_codecs_test.c that belong to that file, unchanged.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_phy.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void test_ldpc_encode_decode_clean_and_scrambled(void) {
    uint8_t info[AR8030_LDPC_K];
    uint8_t cw[AR8030_LDPC_N];
    uint8_t dec[AR8030_LDPC_N];
    int16_t llr[AR8030_LDPC_N];

    for (int i = 0; i < AR8030_LDPC_K; i++) {
        info[i] = (uint8_t)(((i * 73 + 19) ^ (i >> 3)) & 1);
    }
    ar8030_ldpc_encode_word(info, cw);
    assert(ar8030_ldpc_syndrome(cw, NULL, NULL) == 0);

    /* Inject 45 weak bit errors across the 2304-bit codeword. */
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        llr[i] = cw[i] ? (int16_t)-32 : (int16_t)32;
    }
    for (int e = 0; e < 45; e++) {
        int pos = (e * 51 + 7) % AR8030_LDPC_N;
        llr[pos] = cw[pos] ? (int16_t)8 : (int16_t)-8;
    }
    int flips = 0;
    int left = ar8030_ldpc_decode_word(llr, NULL, 12, dec, &flips);
    assert(left == 0);
    assert(flips == 45);
    assert(memcmp(dec, cw, AR8030_LDPC_N) == 0);

    /* Scrambled bits (fixed XOR mask -> nonzero target syndrome, as AR8030 transmits). */
    uint8_t mask[AR8030_LDPC_N];
    uint8_t scrambled[AR8030_LDPC_N];
    uint8_t target[AR8030_LDPC_CHECKS];
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        mask[i] = (uint8_t)(((i * 29 + 5) >> 1) & 1);
        scrambled[i] = (uint8_t)(cw[i] ^ mask[i]);
    }
    (void)ar8030_ldpc_syndrome(mask, NULL, target);
    assert(ar8030_ldpc_syndrome(scrambled, target, NULL) == 0);

    for (int i = 0; i < AR8030_LDPC_N; i++) {
        llr[i] = scrambled[i] ? (int16_t)-28 : (int16_t)28;
    }
    for (int e = 0; e < 30; e++) {
        int pos = (e * 71 + 3) % AR8030_LDPC_N;
        llr[pos] = scrambled[pos] ? (int16_t)6 : (int16_t)-6;
    }
    flips = 0;
    left = ar8030_ldpc_decode_word(llr, target, 12, dec, &flips);
    assert(left == 0);
    assert(flips == 30);
    assert(memcmp(dec, scrambled, AR8030_LDPC_N) == 0);
}

/* Rates 3/4 and 2/3: any word is a code word for the checks it gives itself, as with the scrambled ones on the air */
static void test_ldpc_rate(ar8030_ldpc_rate rate, int checks) {
    uint8_t word[AR8030_LDPC_N], dec[AR8030_LDPC_N], target[AR8030_LDPC_CHECKS];
    int16_t llr[AR8030_LDPC_N];
    uint32_t x = 12345u;
    assert(ar8030_ldpc_checks(rate) == checks && ar8030_ldpc_checks(AR8030_LDPC_R12) == 1152);
    for (int round = 0; round < 20; round++) {
        for (int i = 0; i < AR8030_LDPC_N; i++) {
            x = x * 1664525u + 1013904223u;
            word[i] = (uint8_t)(x >> 31);
        }
        (void)ar8030_ldpc_syndrome_at(rate, word, NULL, target);
        for (int i = 0; i < AR8030_LDPC_N; i++) llr[i] = word[i] ? -50 : 50;
        for (int k = 0; k < 60; k++) { /* 2.6 % wrong, and less sure of themselves */
            x = x * 1664525u + 1013904223u;
            int at = (int)((x >> 8) % AR8030_LDPC_N);
            llr[at] = word[at] ? 15 : -15;
        }
        int flips = 0;
        assert(ar8030_ldpc_decode_word_at(rate, llr, target, 0, dec, &flips) == 0);
        assert(memcmp(dec, word, sizeof word) == 0 && flips > 40 && flips <= 60);
    }
}

/* Both sequences on top of the code words, against values computed apart from the code */
static void test_scrambling(void) {
    static uint16_t tones[24 * 384];
    static uint8_t in_phase[24 * 384], quadrature[24 * 384], data[9216];
    for (int i = 0; i < 24 * 384; i++) tones[i] = (uint16_t)(i % 384 + 24); /* passes DC: 215 -> 216 */
    ar8030_tone_signs(tones, 384, in_phase, quadrature);
    static const int k_at[8] = { 0, 1, 190, 191, 192, 193, 384 + 192, 23 * 384 + 383 };
    static const uint8_t k_in[8] = { 0, 1, 0, 1, 1, 1, 0, 0 }, k_quad[8] = { 1, 0, 1, 0, 0, 0, 0, 0 };
    for (int i = 0; i < 8; i++) assert(in_phase[k_at[i]] == k_in[i] && quadrature[k_at[i]] == k_quad[i]);
    ar8030_data_scrambler(data, sizeof data);
    unsigned ones = 0u, last = 0u;
    for (size_t i = 0; i < sizeof data; i++) ones += data[i];
    for (size_t i = sizeof data - 16u; i < sizeof data; i++) last = last << 1 | data[i];
    assert(ones == 4621u && last == 0xe298u); /* no new start at 4608 */
}

static void test_interleaver(void) {
    /* FNV-1a over the maps taken from recordings */
    static const struct { int mcs, words; uint64_t sum; } k_map[] = {
        { -1, 1, 0x3cb64b7b0d46aa2dull }, { 0, 2, 0x17da08ce9f80e995ull }, { 3, 4, 0xb41f456ff8a23a5dull }, { 5, 4, 0xb41f456ff8a23a5dull }, { 6, 8, 0x72227ce494503d35ull },
        { 8, 8, 0x72227ce494503d35ull }, { 10, 12, 0xf47d36ed678bc04dull },
    };
    static uint16_t at[AR8030_LDPC_MAX_WORDS * AR8030_LDPC_N];
    for (size_t m = 0; m < sizeof k_map / sizeof k_map[0]; m++) {
        static uint8_t seen[AR8030_LDPC_MAX_WORDS * AR8030_LDPC_N];
        const int n = k_map[m].words * AR8030_LDPC_N;
        uint64_t sum = 0xcbf29ce484222325ull;
        memset(seen, 0, sizeof seen);
        assert(ar8030_interleaver(k_map[m].mcs, at) == k_map[m].words);
        for (int i = 0; i < n; i++) {
            assert(at[i] < n && !seen[at[i]]);
            seen[at[i]] = 1u;
            sum = (sum ^ (at[i] & 0xffu)) * 0x100000001b3ull;
            sum = (sum ^ (at[i] >> 8)) * 0x100000001b3ull;
        }
        assert(sum == k_map[m].sum);
    }
    assert(ar8030_interleaver(4, at) == 0);
}

int main(void) {
    test_scrambling();
    test_interleaver();
    test_ldpc_rate(AR8030_LDPC_R34, 576);
    test_ldpc_rate(AR8030_LDPC_R23, 768);
    test_ldpc_encode_decode_clean_and_scrambled();
    printf("ar8030_ldpc_test: all tests passed\n");
    return 0;
}
