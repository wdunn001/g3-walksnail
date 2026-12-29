/*
 * walk_record_fuzz.c — deterministic ASan/UBSan fuzz of walk_file_head(), walk_file_next() and walk_decode_file().
 *
 * walk_record_fuzz [ROUNDS]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include "walk_record.h"
#include "walk_record_fuzz.h"
#include "walk_track.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ROUNDS_DEFAULT 2500u
#define SEEDS        3u

static uint64_t g_s;

static uint32_t rnd(uint32_t n) {
    g_s ^= g_s << 13;
    g_s ^= g_s >> 7;
    g_s ^= g_s << 17;
    return n ? (uint32_t)(g_s >> 20) % n : 0u;
}

static uint8_t rnd_byte(void) { return (uint8_t)rnd(256); }

static void seal(walk_rec *r) { walk_rec_seal(r); }

typedef struct {
    uint8_t *buf;
    size_t   len, cap;
} blob;

static void blob_reserve(blob *b, size_t need) {
    if (need <= b->cap) return;
    size_t cap = b->cap ? b->cap : 4096u;
    while (cap < need) cap *= 2u;
    uint8_t *p = realloc(b->buf, cap);
    assert(p);
    b->buf = p;
    b->cap = cap;
}

static void blob_append(blob *b, const void *p, size_t n) {
    blob_reserve(b, b->len + n);
    if (n) memcpy(b->buf + b->len, p, n);
    b->len += n;
}

static void file_head_rec(blob *b, uint32_t format, uint32_t pick, int follow) {
    walk_rec h;
    memset(&h, 0, sizeof h);
    h.w[0] = WALK_FILE_MAGIC;
    h.w[1] = WALK_FILE_VERSION;
    h.w[2] = WALK_STREAM_HZ;
    h.w[3] = 5805000u;
    h.w[4] = format | pick << 8;
    h.w[5] = (uint32_t)WALK_GAIN_AUTO;
    h.w[6] = follow ? 1u : 0u;
    h.w[7] = WALK_CHUNK;
    seal(&h);
    blob_append(b, &h, sizeof h);
}

static void win_head(walk_rec *h, uint32_t format, uint32_t pick, uint32_t dsp, uint32_t seq, uint32_t at, uint32_t chunks, uint32_t plan) {
    memset(h, 0, sizeof *h);
    h->w[WALK_H_MAGIC] = WALK_HEAD_MAGIC;
    h->w[WALK_H_SEQ] = seq;
    h->w[WALK_H_AT] = at;
    h->w[WALK_H_CHUNKS] = chunks;
    h->w[WALK_H_FORMAT] = format | pick << 8 | dsp << 16;
    h->w[WALK_H_PLAN] = plan;
    h->w[WALK_H_KHZ] = 5805000u;
    seal(h);
}

static void win_tail(walk_rec *t, uint32_t seq, uint32_t sent, uint32_t good, uint32_t blocks, int dsp_state) {
    memset(t, 0, sizeof *t);
    t->w[WALK_T_MAGIC] = WALK_TAIL_MAGIC;
    t->w[WALK_T_SEQ] = seq;
    t->w[WALK_T_SENT] = sent;
    t->w[WALK_T_GOOD] = good;
    t->w[WALK_T_DSP] = blocks | (uint32_t)dsp_state << 16;
    seal(t);
}

static uint64_t bit_mask(unsigned bits) {
    return bits >= 64u ? ~0ull : bits ? ((1ull << bits) - 1ull) : 0ull;
}

static void block_rec(walk_rec *b, uint32_t seq, uint32_t dsp, unsigned idx, uint64_t good, uint32_t done, uint32_t flags) {
    memset(b, 0, sizeof *b);
    b->w[WALK_B_MAGIC] = WALK_BLOCK_MAGIC;
    b->w[WALK_B_SEQ] = seq;
    b->w[WALK_B_WHAT] = idx | dsp << 8 | (flags & 0xfu) << 16;
    b->w[WALK_B_GOOD] = (uint32_t)good;
    b->w[WALK_B_GOOD_2] = (uint32_t)(good >> 32);
    b->w[WALK_B_DONE] = done;
    b->w[WALK_B_PASSES] = 100u + rnd(400u);
    b->w[WALK_B_BEHIND] = (uint32_t)(int32_t)(-300 + (int)rnd(1800u));
    b->w[WALK_B_AT] = (uint32_t)(int32_t)((int)WALK_BEFORE_START + (int)rnd(65u) - 32);
    b->w[WALK_B_START] = (uint32_t)(int32_t)((int)WALK_BEFORE_START + (int)rnd(129u) - 64);
    b->w[WALK_B_STEP] = (uint32_t)(int32_t)(1 + (int)rnd(9u) - 4);
    b->w[WALK_B_UP] = 200u + rnd(800u);
    const uint32_t dc_i = rnd(0x10000u);
    const uint32_t dc_q = rnd(0x10000u);
    b->w[WALK_B_DC] = dc_i | (dc_q << 16);
    b->w[WALK_B_METRIC] = 10000u + rnd(50000u);
    b->w[WALK_B_CYCLES] = 1000u + rnd(5000u);
    seal(b);
}

static int8_t *g_vec;
static size_t g_vec_n;

static void load_vector_once(void) {
    if (g_vec) return;
    FILE *f = fopen("docs/avatar/vectors/qpsk_1port.cs8", "rb");
    assert(f && "docs/avatar/vectors/qpsk_1port.cs8 is required for walk_record_fuzz");
    fseek(f, 0, SEEK_END);
    g_vec_n = (size_t)ftell(f);
    rewind(f);
    g_vec = malloc(g_vec_n);
    assert(g_vec && fread(g_vec, 1, g_vec_n, f) == g_vec_n);
    fclose(f);
}

static void fill_iq(uint8_t *body, size_t n, size_t vec_at) {
    load_vector_once();
    const size_t pairs = g_vec_n >= 2u ? g_vec_n / 2u : 0u;
    for (size_t i = 0; i < n; i += 2u) {
        const size_t o = pairs ? ((vec_at + i / 2u) % pairs) * 2u : 0u;
        body[i] = (uint8_t)g_vec[o];
        body[i + 1u] = pairs ? (uint8_t)g_vec[o + 1u] : 0u;
    }
}

static void append_window(blob *b, uint32_t format, uint32_t pick, uint32_t dsp, uint32_t seq, uint32_t at, uint32_t h_chunks, uint32_t sent, uint32_t good,
                          size_t vec_off, unsigned bad_sum, unsigned short_body) {
    walk_rec h, t;
    win_head(&h, format, pick, dsp, seq, at, h_chunks, 1u);
    if (bad_sum == 1u) h.w[WALK_H_CHECK] ^= 1u;
    else if (bad_sum == 2u) h.w[0] ^= 0x10000u;
    blob_append(b, &h, sizeof h);
    const size_t sb = walk_sample_bytes(format);
    const size_t sample_n = (size_t)sent * WALK_CHUNK * sb;
    uint32_t block_bytes = 0u;
    uint8_t block_tail[WALK_BLOCKS_MAX];
    if (((dsp & WALK_DSP_ONLY) || rnd(7) == 0) && (dsp & 0xffu)) {
        const uint32_t each = walk_dsp_bytes(dsp & 0xffu);
        if (each && each + sizeof(walk_rec) <= WALK_BLOCKS_MAX) {
            walk_rec br;
            const unsigned pairs = 8u * (dsp & WALK_DSP_MOD);
            const unsigned words = 2u * pairs;
            const uint64_t g0 = (uint64_t)rnd(0x10000u);
            const uint64_t g1 = (uint64_t)rnd(0x10000u);
            const uint64_t g2 = (uint64_t)rnd(0x10000u);
            const uint64_t good = bit_mask(words) & (g0 | (g1 << 16) | (g2 << 32));
            const uint32_t done = (uint32_t)(bit_mask(pairs) & (uint64_t)rnd(1u << (pairs < 16u ? pairs : 16u)));
            const uint32_t flags = (uint32_t)rnd(8u);
            block_rec(&br, seq, dsp & 0xffu, (unsigned)rnd(4), good ? good : 1ull, done ? done : 1u, flags);
            for (uint32_t i = 0; i < each; i++) block_tail[i] = rnd_byte();
            memcpy(block_tail + each, &br, sizeof br);
            block_bytes = (uint32_t)(each + sizeof br);
        }
    }
    uint8_t *samples = calloc(1, sample_n + block_bytes + (sample_n + block_bytes ? 0u : 1u));
    assert(samples);
    if (sample_n && !(dsp & WALK_DSP_ONLY)) fill_iq(samples, sample_n, vec_off);
    if (block_bytes) memcpy(samples + sample_n, block_tail, block_bytes);
    win_tail(&t, seq, sent, good, block_bytes, WALK_DSP_IS_ON);
    if (bad_sum == 3u) t.w[WALK_T_SEQ] ^= 1u;
    blob_append(b, &t, sizeof t);
    if (short_body && sample_n > 8u) blob_append(b, samples, sample_n / 4u);
    else blob_append(b, samples, sample_n + block_bytes);
    free(samples);
}

static void fuzz_read_blob(const blob *b) {
    FILE *f = fmemopen(b->buf, b->len, "rb");
    assert(f);
    walk_rec head;
    (void)walk_file_head(f, &head);
    walk_window w = { .room = WALK_WINDOW_BYTES, .data = malloc(WALK_WINDOW_BYTES) };
    assert(w.data);
    for (;;) {
        const int k = walk_file_next(f, &w);
        if (k <= 0) break;
    }
    free(w.data);
    fclose(f);
}

static void fuzz_decode_blob(const blob *b, walk_decode_result *out) {
    FILE *f = fmemopen(b->buf, b->len, "rb");
    assert(f);
    walk_decode_result r;
    (void)walk_decode_file(f, NULL, &r);
    fclose(f);
    if (out) *out = r;
}

static void reseal_file(blob *b) {
    if (b->len < sizeof(walk_rec)) return;
    seal((walk_rec *)b->buf);
}

static void reseal_at(blob *b, size_t off) {
    if (off + sizeof(walk_rec) > b->len) return;
    seal((walk_rec *)(b->buf + off));
}

static void round_build(unsigned kind) {
    blob b = { 0 };
    if (kind < 4u) {
        const uint32_t pick = rnd(8);
        const int follow = (int)rnd(2);
        file_head_rec(&b, (uint32_t)kind, pick, follow);
    } else if (kind < 8u) {
        const uint32_t format = WALK_F_COUNT + rnd(4);
        const uint32_t pick = rnd(8);
        const int follow = (int)rnd(2);
        file_head_rec(&b, format, pick, follow);
    } else {
        const uint32_t fmt = rnd(6) == 0 ? WALK_F_COUNT + rnd(4) : (uint32_t)rnd(WALK_F_COUNT);
        const uint32_t pick = rnd(8);
        const uint32_t dsp = rnd(8) ? (uint32_t)(rnd(4) ? WALK_DSP_MOD : WALK_DSP_MOD | WALK_DSP_ONLY) : 0u;
        const int follow = (int)rnd(2);
        file_head_rec(&b, fmt, pick, follow);
        const unsigned wins = 1u + rnd(6);
        for (unsigned i = 0; i < wins; i++) {
            const uint32_t sent = 1u + rnd(WALK_CHUNKS_MAX + 3u);
            const uint32_t good = rnd(sent + 2u);
            const uint32_t win_fmt = rnd(5) == 0 ? WALK_F_COUNT + rnd(4) : fmt;
            const uint32_t win_pick = rnd(5) == 0 ? rnd(256) : pick;
            const uint32_t at = rnd(WALK_STREAM_WRAP);
            const uint32_t h_chunks = 1u + rnd(WALK_CHUNKS_MAX + 4u);
            const unsigned bad_sum = (unsigned)rnd(5);
            const unsigned short_body = rnd(6) == 0;
            const size_t head_off = b.len;
            append_window(&b, win_fmt, win_pick, dsp, (uint32_t)i, at, h_chunks, sent, good, (size_t)i * 119296u, bad_sum, short_body);
            if (rnd(4) == 0) {
                walk_rec *wh = (walk_rec *)(b.buf + head_off);
                wh->w[WALK_H_AT] = rnd(WALK_STREAM_WRAP);
                wh->w[WALK_H_CHUNKS] = 1u + rnd(WALK_CHUNKS_MAX + 4u);
                reseal_at(&b, head_off);
            }
        }
    }
    if (b.len >= sizeof(walk_rec) && rnd(5) == 0) {
        walk_rec *fh = (walk_rec *)b.buf;
        const uint32_t format = rnd(16);
        const uint32_t pick = rnd(256);
        fh->w[4] = format | (pick << 8);
        reseal_file(&b);
    }
    if (rnd(4) == 0) {
        const size_t cut = rnd((uint32_t)(b.len + 1));
        b.len = cut < b.len ? cut : b.len;
    }
    if (rnd(9) == 0) {
        const size_t at = rnd((uint32_t)b.len);
        const size_t n = 1u + rnd(128);
        for (size_t i = 0; i < n && at + i < b.len; i++) b.buf[at + i] = rnd_byte();
    } else if (rnd(7) == 0 && b.len >= sizeof(walk_rec)) {
        walk_rec *fh = (walk_rec *)b.buf;
        fh->w[2] ^= (uint32_t)(1u << rnd(20));
        reseal_file(&b);
    }
    fuzz_read_blob(&b);
    if (rnd(3) != 0) fuzz_decode_blob(&b, NULL);
    free(b.buf);
}

static void round_vector_decode(void) {
    blob b = { 0 };
    file_head_rec(&b, WALK_F_ONE8, 0u, 0);
    append_window(&b, WALK_F_ONE8, 0u, 0u, 0u, 50000u, WALK_BURST_CHUNKS, WALK_BURST_CHUNKS, WALK_BURST_CHUNKS, WALK_BURST - WALK_BEFORE_START, 0u, 0u);
    walk_decode_result r;
    fuzz_decode_blob(&b, &r);
    assert(r.windows >= 1u && r.bursts >= 1u && r.how != 0u && "vector window must decode at least one burst");
    free(b.buf);
}

static void round_dsp_only_decode(void) {
    blob b = { 0 };
    file_head_rec(&b, WALK_F_ONE8, 0u, 0);
    append_window(&b, WALK_F_ONE8, 0u, WALK_DSP_MOD | WALK_DSP_ONLY, 0u, 42000u, 1u, 1u, 1u, 0u, 0u, 0u);
    walk_decode_result r;
    fuzz_decode_blob(&b, &r);
    assert(r.windows >= 1u && "dsp-only window must be read");
    free(b.buf);
}

/* Declared body bytes must not pass the reader when they exceed WALK_WINDOW_BYTES. */
static void regression_huge_blocks(void) {
    const uint32_t blocks = 0xffffu;
    const size_t  body = (size_t)WALK_CHUNKS_MAX * WALK_CHUNK * walk_sample_bytes(WALK_F_QUAD8) + blocks;
    assert(body > WALK_WINDOW_BYTES);
    blob b = { 0 };
    file_head_rec(&b, WALK_F_QUAD8, 0u, 0);
    walk_rec h, t;
    win_head(&h, WALK_F_QUAD8, 0u, 0u, 0u, 1000u, WALK_CHUNKS_MAX, 1u);
    blob_append(&b, &h, sizeof h);
    win_tail(&t, 0u, WALK_CHUNKS_MAX, WALK_CHUNKS_MAX, blocks, WALK_DSP_IS_ON);
    blob_append(&b, &t, sizeof t);
    uint8_t *junk = calloc(1, body);
    assert(junk);
    blob_append(&b, junk, body);
    free(junk);
    FILE *f = fmemopen(b.buf, b.len, "rb");
    assert(f);
    walk_rec head;
    assert(walk_file_head(f, &head) == 0);
    walk_window w = { .room = WALK_WINDOW_BYTES, .data = malloc(WALK_WINDOW_BYTES) };
    assert(w.data);
    assert(walk_file_next(f, &w) == -1);
    assert(walk_record_fuzz_hits()->file_next_room >= 1u);
    free(w.data);
    fclose(f);
    free(b.buf);
}

static void regression_truncated_after_head(void) {
    blob b = { 0 };
    file_head_rec(&b, WALK_F_ONE8, 0u, 0);
    walk_rec h;
    win_head(&h, WALK_F_ONE8, 0u, 0u, 0u, 0u, 1u, 1u);
    blob_append(&b, &h, sizeof h);
    FILE *f = fmemopen(b.buf, b.len, "rb");
    assert(f);
    walk_rec head;
    assert(walk_file_head(f, &head) == 0);
    walk_window w = { .room = WALK_WINDOW_BYTES, .data = malloc(WALK_WINDOW_BYTES) };
    assert(w.data);
    assert(walk_file_next(f, &w) == -1);
    assert(walk_record_fuzz_hits()->file_next_bad_tail >= 1u);
    free(w.data);
    fclose(f);
    free(b.buf);
}

static void round_bad_file_version(void) {
    blob b = { 0 };
    walk_rec h;
    memset(&h, 0, sizeof h);
    h.w[0] = WALK_FILE_MAGIC;
    h.w[1] = 99u;
    h.w[2] = WALK_STREAM_HZ;
    seal(&h);
    blob_append(&b, &h, sizeof h);
    fuzz_read_blob(&b);
    free(b.buf);
}

#define NEED(H) assert((H) && "fuzz never reached " #H)

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const unsigned rounds = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 0) : ROUNDS_DEFAULT;

    walk_record_fuzz_hit_reset();
    regression_huge_blocks();
    regression_truncated_after_head();

    static const uint64_t seeds[SEEDS] = { 0x243f6a8885a308d3ull, 0x13198a2e03707344ull, 0xa4093822299f31d0ull };
    for (unsigned s = 0; s < SEEDS; s++) {
        g_s = seeds[s];
        round_dsp_only_decode();
        for (unsigned r = 0; r < rounds; r++) {
            if ((r & 31u) == 0u) round_vector_decode();
            if ((r & 63u) == 17u) round_bad_file_version();
            round_build((unsigned)rnd(24));
        }
    }

    const walk_record_fuzz_hit *h = walk_record_fuzz_hits();
    assert(h);
    printf("walk_record_fuzz: head fail %u bad %u ver %u ok %u | next eof %u badh %u badt %u badlen %u room %u short %u ok %u\n", h->file_head_read_fail,
           h->file_head_bad, h->file_head_version, h->file_head_ok, h->file_next_eof, h->file_next_bad_head, h->file_next_bad_tail, h->file_next_bad_len,
           h->file_next_room, h->file_next_short_body, h->file_next_ok);
    printf("walk_record_fuzz: decode setup_fail %u window %u slow %u picture %u bursts %u dsp %u eof %u read_err %u\n", h->decode_setup_fail, h->decode_window,
           h->decode_slow, h->decode_picture, h->decode_bursts, h->decode_dsp, h->decode_eof, h->decode_read_err);

    NEED(h->file_head_read_fail);
    NEED(h->file_head_bad);
    NEED(h->file_head_version);
    NEED(h->file_head_ok);
    NEED(h->file_next_eof);
    NEED(h->file_next_bad_head);
    NEED(h->file_next_bad_tail);
    NEED(h->file_next_bad_len);
    NEED(h->file_next_room);
    NEED(h->file_next_short_body);
    NEED(h->file_next_ok);
    NEED(h->decode_setup_fail);
    NEED(h->decode_window);
    NEED(h->decode_bursts);
    NEED(h->decode_dsp);
    NEED(h->decode_eof);
    NEED(h->decode_read_err);
    /* decode_picture needs a full HEVC access-unit chain; this fuzz only proves burst find and DSP consumption. */

    puts("walk_record_fuzz: ok");
    return 0;
}