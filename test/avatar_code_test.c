/*
 * avatar_code_test.c: the decoder without the rest (avatar_code.h) does what the fpvOS mod's does behind avatar_ldpc.h, to the last bit: words, bits changed and
 * checks left, over noise from none to hopeless, with any number of passes, and with values no receiver makes.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_code.h"
#include "avatar_ldpc.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t g_s = 5;
static double uniform(void) {
    g_s ^= g_s << 13, g_s ^= g_s >> 7, g_s ^= g_s << 17;
    return (double)(g_s >> 11) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2 * log(1 - uniform())) * cos(6.283185307179586 * uniform()); }

int main(void) {
    _Static_assert(AVATAR_CODE_N == AR8030_LDPC_N && AVATAR_CODE_K == AR8030_LDPC_K && AVATAR_CODE_CHECKS == AR8030_LDPC_CHECKS && AVATAR_CODE_ODD_ROW == AVATAR_LDPC_INVERTED_ROW, "the same code");
    /* the order: that of two words at MCS 0, where place p on air has entry p mod 768 */
    static uint16_t at[2 * AR8030_LDPC_N], order[AVATAR_CODE_THIRD];
    assert(ar8030_interleaver(0, at) == 2);
    avatar_code_order(order);
    for (int c = 0; c < 2 * AR8030_LDPC_N; c++) assert(order[at[c] % 768] == c % 768);
    int right = 0, failed = 0;
    long changed = 0;
    for (int n = 0; n < 3000; n++) {
        uint8_t info[AR8030_LDPC_K], word[AR8030_LDPC_N], a[AR8030_LDPC_N], b[AR8030_LDPC_N], odd[AR8030_LDPC_CHECKS] = { 0 };
        int16_t soft[AR8030_LDPC_N];
        for (int i = 0; i < AR8030_LDPC_K; i++) info[i] = uniform() < 0.5;
        ar8030_ldpc_encode_word(info, word);
        avatar_ldpc_flip_bits(word);
        assert(avatar_code_failing(word) == 0);
        const double noise = 1.2 * uniform(), size = exp(1 + 9 * uniform());
        for (int i = 0; i < AR8030_LDPC_N; i++) {
            const double v = size * ((word[i] ? -1 : 1) + noise * gauss());
            soft[i] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
            if (n % 10 == 9) soft[i] = (int16_t)(uint16_t)(uniform() * 65536); /* anything */
        }
        const int passes = 1 + n % 30;
        int ta, tb;
        const int la = avatar_code_decode(soft, passes, a, &ta), lb = avatar_ldpc_decode_word(soft, passes, b, &tb);
        assert(la == lb && ta == tb && !memcmp(a, b, sizeof a));
        memset(odd + AVATAR_CODE_ODD_ROW * AVATAR_CODE_Z, 1, AVATAR_CODE_Z);
        assert(avatar_code_failing(a) == la && ar8030_ldpc_syndrome(a, odd, NULL) == la);
        if (!la && n % 10 != 9) assert(!memcmp(a, word, sizeof a)), right++;
        failed += la != 0, changed += ta;
    }
    assert(right > 500 && failed > 500);
    printf("avatar_code_test: ok: 3000 words the same, %d right, %d not decoded, %ld bits changed\n", right, failed, changed);
    return 0;
}
