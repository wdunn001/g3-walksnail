/*
 * avatar_dsp_path_test.c: blocks that the DSP corrected become the same stream as those of the C receiver: a burst's four are taken together, and a long silence is noticed.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define main stream_test_main
#include "avatar_stream_test.c"
#undef main

#include "avatar_dsp.h"
#include "avatar_phy.h"
#include "walk_receiver.h"
#include "walk_stream.h"

enum { WORDS = 16, PAIRS = WORDS / 2 };

/* A block as the DSP leaves it: the other way round of avatar_dsp_block() */
static void left(uint8_t *body, const uint8_t *data) {
    memset(body, 0, PAIRS * AVATAR_DSP_PAIR);
    for (int w = 0; w < WORDS; w++) {
        for (int i = 0; i < AVATAR_CODE_K; i++) {
            const int bit = (data[144 * w + i / 8] >> (7 - i % 8) & 1) ^ avatar_scramble_bit(avatar_phy_get(), w, i), q = i / 16, v = q % 5;
            const int at = 16 - (72 - v + 4) / 5 + q / 5;
            uint8_t *half = body + w % PAIRS * AVATAR_DSP_PAIR + AVATAR_DSP_HEAD + 2 * (w / PAIRS) + 64 * v + 4 * (i % 16);
            half[at / 8] |= (uint8_t)(bit << at % 8);
        }
    }
}

typedef struct { const uint8_t *data[4]; uint64_t good[4]; int at; /* its number on the air */ } sent;

static size_t by_dsp(const sent *b, size_t n, uint8_t *out) {
    static uint8_t slot[PAIRS * AVATAR_DSP_PAIR + sizeof(walk_rec)], data[AVATAR_BLOCK_BYTES_MAX];
    const walk_receiver_ops *ops = walk_receiver_radio();
    walk_sink k = sink();
    void *rx = ops->open(&k);
    assert(rx);
    for (size_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < 4; j++) {
            walk_rec r = { { 0 } };
            left(slot, b[i].data[j]);
            r.w[WALK_B_MAGIC] = WALK_BLOCK_MAGIC, r.w[WALK_B_SEQ] = (uint32_t)i, r.w[WALK_B_WHAT] = j | 1u << 8;
            r.w[WALK_B_GOOD] = (uint32_t)b[i].good[j], r.w[WALK_B_DONE] = 0xffu, r.w[WALK_B_START] = 5120u;
            walk_rec_seal(&r);
            memcpy(slot + sizeof slot - sizeof r, &r, sizeof r);
            if (b[i].good[j]) assert(avatar_dsp_block(slot, PAIRS, b[i].good[j], data) == b[i].good[j] && !memcmp(data, b[i].data[j], 144 * WORDS));
            const walk_dsp_result one = { .type = WALK_DSP_AVATAR, .data = slot, .len = sizeof slot, .tick = (uint32_t)(b[i].at * 7163.055 * 122.88) };
            assert(ops->push_dsp(rx, &one) == 0);
        }
    }
    ops->flush(rx);
    ops->close(rx);
    memcpy(out, g.all, g.len);
    return g.len;
}
static size_t by_c(const sent *b, size_t n, uint8_t *out) {
    static avatar_stream s;
    static const int words[4] = { WORDS, WORDS, WORDS, WORDS };
    walk_sink k = sink();
    assert(!avatar_stream_init(&s, &k));
    for (size_t i = 0; i < n; i++) {
        if (i && b[i].at - b[i - 1].at > AVATAR_GAP) avatar_stream_gap(&s);
        avatar_stream_burst(&s, b[i].data, words, b[i].good);
    }
    avatar_stream_flush(&s);
    avatar_stream_free(&s);
    memcpy(out, g.all, g.len);
    return g.len;
}

int main(void) {
    static uint8_t v[1 << 20], b[6000][6912], none[2304], x[1 << 20], y[1 << 20];
    static sent s[1500];
    size_t n = 0;
    for (int k = 0; k < 200; k++) n += picture(v + n, k % 30 == 0, 400, NULL);
    const size_t all = cut(v, n, WORDS, b, 0) / 4;
    assert(all > 100 && all < 1400);
    for (int what = 0; what < 22; what++) { /* nothing is wrong; an empty burst after a block, or a burst, that was not read; silences */
        size_t m = 0;
        for (size_t i = 0; i < all; i++) {
            const size_t gone = what >= 3 ? 55 + (size_t)what : 0, from = i < 13 ? i : i + gone;
            if (from >= all) break;
            sent *t = &s[m++];
            t->at = (int)from;
            for (int j = 0; j < 4; j++) t->data[j] = b[4 * from + (size_t)j], t->good[j] = 0xffff;
            if ((what == 1 || what == 2) && i == 5) {
                for (int j = what == 1 ? 3 : 0; j < 4; j++) t->good[j] = 0;
                block(none, WORDS, 23, NULL, 0, NULL, 0);
                s[m] = (sent){ { none, none, none, none }, { 0xffff, 0xffff, 0xffff, 0xffff }, (int)i };
                m++;
            }
        }
        const size_t c = by_c(s, m, x), d = by_dsp(s, m, y);
        const int same = c == d && c && !memcmp(x, y, c);
        printf("%d: %zu bytes, %zu%s\n", what, c, d, same ? "" : "  DIFFERENT");
        if (!same) return 1;
    }
    printf("avatar_dsp_path_test: OK\n");
    return 0;
}
