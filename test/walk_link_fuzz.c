/*
 * walk_link_fuzz.c — deterministic structured fuzz of USB transfer records for walk_parse, walk_link_window and walk_feed.
 *
 * walk_link_fuzz [ROUNDS]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "walk_bridge.h"
#include "walk_feed.h"
#include "walk_link.h"
#include "walk_receiver.h"

#define ROUNDS_DEFAULT 350u
#define SEEDS 3u

static uint64_t g_s;

static uint32_t rnd(uint32_t n) {
    g_s ^= g_s << 13;
    g_s ^= g_s >> 7;
    g_s ^= g_s << 17;
    return n ? (uint32_t)(g_s >> 20) % n : 0u;
}

static uint8_t rnd_byte(void) {
    return (uint8_t)rnd(256);
}

static void seal(walk_rec *r) { walk_rec_seal(r); }

static void flip_rec_bytes(walk_rec *r) {
    const unsigned n = 1u + rnd(12u);
    for (unsigned i = 0; i < n; i++) ((uint8_t *)r)[rnd((uint32_t)sizeof *r)] ^= (uint8_t)(1u << (rnd(8u)));
    seal(r);
}

static void *fuzz_rx_open(const walk_sink *sink) {
    static walk_sink s;
    if (sink) s = *sink;
    return &s;
}
static int fuzz_rx_iq(void *rx, const walk_iq *iq) {
    (void)rx;
    assert(iq->antenna < 4u);
    return 0;
}
static int fuzz_rx_dsp(void *rx, const walk_dsp_result *r) { (void)rx; (void)r; return 0; }
static void fuzz_rx_flush(void *rx) { (void)rx; }
static uint32_t fuzz_rx_how(void *rx) {
    (void)rx;
    return WALK_DSP_MOD | WALK_DSP_ANT(0u);
}
static const walk_receiver_ops g_fuzz_ops = {
    .name = "fuzz", .want = { .rate_hz = WALK_STREAM_HZ, .antennas = 0x0fu },
    .open = fuzz_rx_open, .push_iq = fuzz_rx_iq, .push_dsp = fuzz_rx_dsp, .dsp_how = fuzz_rx_how, .flush = fuzz_rx_flush,
    .close = fuzz_rx_flush,
};

static uint8_t *exact_copy(const uint8_t *p, size_t n) {
    uint8_t *q = malloc(n ? n : 1u);
    assert(q);
    if (n) memcpy(q, p, n);
    return q;
}

static walk_parser g_xfer_p;
static walk_window g_xfer_w;
static int g_whole; /* 1: transfers arrive as they were sent, never in pieces */

static int push_xfer(walk_parser *p, walk_window *w, const uint8_t *data, size_t n) {
    int whole = 0;
    if (!n) return 0;
    if (!g_whole && rnd(5) == 0) {
        size_t at = 0;
        while (at < n) {
            size_t piece = 1u + rnd(n - at > 2048u ? 2048u : (uint32_t)(n - at));
            uint8_t *own = exact_copy(data + at, piece);
            whole |= walk_parse(p, w, own, piece);
            free(own);
            at += piece;
        }
        return whole;
    }
    uint8_t *own = exact_copy(data, n);
    whole = walk_parse(p, w, own, n);
    free(own);
    return whole;
}

static void xfer_stream_end(uint32_t status) {
    uint8_t m[16];
    memcpy(m, (uint32_t[]){ FPVS_MAGIC, FPVS_CMD_STREAM, status, 0u }, 16);
    push_xfer(&g_xfer_p, &g_xfer_w, m, sizeof m);
}

static void head_rec(walk_rec *h, uint32_t format, uint32_t pick, uint32_t dsp, uint32_t seq, uint32_t at, uint32_t chunks, uint32_t plan) {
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

static void tail_rec(walk_rec *t, uint32_t seq, uint32_t sent, uint32_t good, uint32_t block_bytes, int dsp_state) {
    memset(t, 0, sizeof *t);
    t->w[WALK_T_MAGIC] = WALK_TAIL_MAGIC;
    t->w[WALK_T_SEQ] = seq;
    t->w[WALK_T_SENT] = sent;
    t->w[WALK_T_GOOD] = good;
    t->w[WALK_T_DSP] = block_bytes | (uint32_t)dsp_state << 16;
    seal(t);
}

static void block_rec(walk_rec *b, uint32_t seq, uint32_t dsp, unsigned idx) {
    memset(b, 0, sizeof *b);
    b->w[WALK_B_MAGIC] = WALK_BLOCK_MAGIC;
    b->w[WALK_B_SEQ] = seq;
    b->w[WALK_B_WHAT] = idx | dsp << 8;
    b->w[WALK_B_AT] = WALK_BEFORE_START;
    b->w[WALK_B_METRIC] = 20000u;
    seal(b);
}

static size_t pack_record_xfer(uint8_t *out, size_t room, const walk_rec *r, const uint8_t *body, size_t body_n) {
    const size_t need = body_n + sizeof *r;
    if (need > room) return 0;
    if (body_n) memcpy(out, body, body_n);
    memcpy(out + body_n, r, sizeof *r);
    return need;
}

static int8_t *g_vec;
static size_t g_vec_n;

static void load_vector_once(void) {
    if (g_vec) return;
    FILE *f = fopen("docs/avatar/vectors/qpsk_1port.cs8" /* a burst with its start signal */, "rb");
    assert(f);
    fseek(f, 0, SEEK_END);
    g_vec_n = (size_t)ftell(f);
    rewind(f);
    assert(g_vec_n > 16384u && g_vec_n <= 1u << 20);
    g_vec = malloc(g_vec_n);
    assert(g_vec);
    assert(fread(g_vec, 1, g_vec_n, f) == g_vec_n);
    fclose(f);
}

static walk_link g_link;
static unsigned g_block_whole_try, g_block_whole_ok;
static unsigned g_kind8_bad_block_toggle;

/* n bytes of 8-bit samples of one antenna: the vector's burst where a window has it, silence around it */
static void fill_iq(uint8_t *body, size_t n) {
    load_vector_once();
    const size_t before = 2u * (size_t)WALK_BEFORE_START;
    for (size_t i = 0; i < n; i++) body[i] = i >= before && i - before < g_vec_n ? (uint8_t)g_vec[i - before] : 0u;
}

static int deliver_window(walk_parser *p, walk_window *w, walk_link *link, uint32_t format, uint32_t pick, uint32_t dsp_hi, uint32_t seq, uint32_t at,
                          uint32_t chunks, uint32_t good, uint32_t plan, unsigned split) {
    walk_rec h, t;
    head_rec(&h, format, pick, dsp_hi, seq, at, chunks, plan);
    const uint32_t sb = walk_sample_bytes(format);
    const size_t sample_n = (size_t)chunks * WALK_CHUNK * sb;
    uint8_t *samples = calloc(1, sample_n + WALK_REC_BYTES);
    assert(samples);
    if (!(dsp_hi & WALK_DSP_ONLY)) fill_iq(samples, sample_n);
    tail_rec(&t, seq, chunks, good, 0u, WALK_DSP_IS_ON);
    uint8_t buf[WALK_WINDOW_BYTES + WALK_REC_BYTES];
    const size_t hn = pack_record_xfer(buf, sizeof buf, &h, NULL, 0);
    int whole = push_xfer(p, w, buf, hn);
    if (split) {
        size_t off = 0;
        while (off < sample_n) {
            const size_t piece = 1024u * (1u + rnd(3u));
            const size_t n = piece > sample_n - off ? sample_n - off : piece;
            whole |= push_xfer(p, w, samples + off, n);
            off += n;
        }
        pack_record_xfer(buf, sizeof buf, &t, NULL, 0);
        whole |= push_xfer(p, w, buf, WALK_REC_BYTES);
    } else {
        const size_t tn = pack_record_xfer(buf, sizeof buf, &t, samples, sample_n);
        whole |= push_xfer(p, w, buf, tn);
    }
    free(samples);
    if (whole && link) (void)walk_link_window(link, w);
    return whole;
}

static void fuzz_link_lock_round(void) {
    static uint32_t seq = 1u, at = 30000u, inited;
    if (!inited) {
        memset(&g_xfer_p, 0, sizeof g_xfer_p);
        inited = 1u;
    }
    const uint32_t use_seq = seq + 1u + rnd(2u);
    seq = use_seq;
    const uint32_t chunks = WALK_BURST_CHUNKS;
    g_whole = 1; /* this one is to be found and followed */
    (void)deliver_window(&g_xfer_p, &g_xfer_w, &g_link, WALK_F_ONE8, rnd(256u), 0u, use_seq, at, chunks, chunks, g_link.track.plan.id, rnd(2u));
    g_whole = 0;
    at = walk_add(at, g_link.track.plan.period ? g_link.track.plan.period : 160452u);
}

/* One DSP block per radio transfer (payload then record), tail on its own; must complete whole. */
static void fuzz_radio_block_whole_round(void) {
    walk_rec h, t, b;
    const uint32_t dsp = WALK_DSP_MOD;
    const uint32_t each = walk_dsp_bytes(dsp);
    const uint32_t seq = 11u + rnd(8u);
    const uint32_t at = 20000u + rnd(1024u);
    memset(&g_xfer_p, 0, sizeof g_xfer_p);
    g_xfer_w.bytes = g_xfer_w.chunks = g_xfer_w.blocks = 0u;
    const int save_whole = g_whole;
    g_whole = 1;
    head_rec(&h, WALK_F_ONE8, 0u, dsp, seq, at, 1u, 1u);
    const size_t sample_n = WALK_CHUNK * 2u;
    const size_t block_n = (size_t)each + sizeof b;
    uint8_t *samples = calloc(1, sample_n);
    uint8_t *block = calloc(1, block_n);
    assert(samples && block);
    fill_iq(samples, sample_n);
    memset(block, 0, each);
    block_rec(&b, seq, dsp, rnd(4u));
    memcpy(block + each, &b, sizeof b);
    tail_rec(&t, seq, 1u, 1u, (uint32_t)block_n, WALK_DSP_IS_ON);
    uint8_t xfb[WALK_REC_BYTES];
    push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0));
    push_xfer(&g_xfer_p, &g_xfer_w, samples, sample_n);
    push_xfer(&g_xfer_p, &g_xfer_w, block, block_n);
    assert(g_xfer_p.open);
    const int whole = push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &t, NULL, 0));
    assert(whole);
    size_t bat = 0;
    walk_rec br;
    while (walk_block_next(&g_xfer_w, &bat, &br) != NULL) (void)br;
    if (rnd(4u) == 0) (void)walk_link_window(&g_link, &g_xfer_w);
    g_whole = save_whole;
    free(block);
    free(samples);
}

static void fuzz_dsp_only_round(void) {
    walk_rec h, t, b;
    const uint32_t dsp = WALK_DSP_MOD | WALK_DSP_ONLY;
    const uint32_t each = walk_dsp_bytes(WALK_DSP_MOD);
    memset(&g_xfer_p, 0, sizeof g_xfer_p);
    g_whole = 1;
    head_rec(&h, WALK_F_ONE8, 0u, dsp, rnd(1000u), rnd(WALK_STREAM_WRAP), 1u, 1u);
    const size_t block_n = each + sizeof b;
    uint8_t *blob = calloc(1, block_n + WALK_REC_BYTES);
    assert(blob);
    memset(blob, 0, each);
    block_rec(&b, h.w[WALK_H_SEQ], dsp, 0u); /* the block names its DSP setting as the header does */
    memcpy(blob + each, &b, sizeof b);
    tail_rec(&t, h.w[WALK_H_SEQ], 0u, 0u, (uint32_t)block_n, WALK_DSP_IS_ON);
    const size_t xfer_n = block_n + WALK_REC_BYTES;
    uint8_t *buf = calloc(1, xfer_n);
    assert(buf);
    push_xfer(&g_xfer_p, &g_xfer_w, buf, pack_record_xfer(buf, xfer_n, &h, NULL, 0));
    /* the block ends its transfer with its record, the trailer has one of its own */
    push_xfer(&g_xfer_p, &g_xfer_w, blob, block_n);
    const int whole = push_xfer(&g_xfer_p, &g_xfer_w, buf, pack_record_xfer(buf, xfer_n, &t, NULL, 0));
    assert(whole);
    (void)walk_link_window(&g_link, &g_xfer_w);
    g_whole = 0;
    free(buf);
    free(blob);
}

static void fuzz_parse_round_kind(unsigned kind) {
    memset(&g_xfer_p, 0, sizeof g_xfer_p);
    if (kind == 0) {
        xfer_stream_end(rnd(0x10000u));
        return;
    }
    if (kind == 1) {
        uint8_t junk[1u + rnd(4000)];
        for (size_t i = 0; i < sizeof junk; i++) junk[i] = rnd_byte();
        push_xfer(&g_xfer_p, &g_xfer_w, junk, sizeof junk);
        return;
    }
    if (kind == 23) {
        fuzz_dsp_only_round();
        return;
    }
    if (kind == 22) {
        fuzz_link_lock_round();
        return;
    }
    if (kind == 21) {
        const int save = g_whole;
        g_whole = 1;
        (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_ONE8, 0u, 0u, 5u, 2000u, 4u, 2u, 1u, 0);
        g_whole = save;
        return;
    }
    if (kind == 20) {
        static uint32_t lost_seq;
        if (!g_xfer_p.begun) (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_ONE8, 0u, 0u, 0u, 1000u, 1u, 1u, 1u, 0);
        lost_seq = g_xfer_p.last_seq + 3u;
        (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_ONE8, 0u, 0u, lost_seq, 1200u, 1u, 1u, 1u, 0);
        return;
    }
    if (kind == 19) {
        (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_PAIR8, 0u, 0u, 0u, WALK_STREAM_WRAP - 100u, 2u, 2u, 1u, 0);
        (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_PAIR8, 0u, 0u, 1u, 50u, 2u, 2u, 1u, 0);
        return;
    }
    if (kind == 18) {
        const uint32_t chunks = 1u + rnd(4u);
        const uint32_t seq0 = g_xfer_p.begun ? g_xfer_p.last_seq + 1u : rnd(64u);
        const uint32_t at_hi = WALK_STREAM_WRAP - 1u - rnd(1024u);
        const uint32_t seq1 = seq0 + 2u + rnd(8u);
        const uint32_t at_lo = rnd(1024u);
        (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_ONE8, rnd(256u), 0u, seq0, at_hi, chunks, chunks, rnd(100u), rnd(2u));
        (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_ONE8, rnd(256u), 0u, seq1, at_lo, chunks, chunks, rnd(100u), rnd(2u));
        return;
    }
    if (kind == 17) {
        const uint32_t chunks = 1u + rnd(3u);
        const uint32_t seq0 = g_xfer_p.begun ? g_xfer_p.last_seq + 1u : rnd(64u);
        const uint32_t seq1 = seq0 + 1u + rnd(4u);
        const uint32_t fmt = rnd(2u) ? WALK_F_PAIR8 : WALK_F_ONE8;
        (void)deliver_window(&g_xfer_p, &g_xfer_w, &g_link, fmt, rnd(256u), rnd(4u) == 0u ? WALK_DSP_MOD : 0u, seq0,
                              WALK_STREAM_WRAP - 400u - rnd(4000u), chunks, chunks, rnd(100u), rnd(2u));
        if (rnd(4u) == 0u) {
            walk_rec h;
            head_rec(&h, fmt, rnd(256u), 0u, seq1, rnd(2048u), chunks, rnd(100u));
            if (rnd(3u) == 0) flip_rec_bytes(&h);
            uint8_t buf[WALK_REC_BYTES];
            push_xfer(&g_xfer_p, &g_xfer_w, buf, pack_record_xfer(buf, sizeof buf, &h, NULL, 0));
        }
        (void)deliver_window(&g_xfer_p, &g_xfer_w, &g_link, fmt, rnd(256u), 0u, seq1, rnd(2048u), chunks, chunks, rnd(100u), rnd(2u));
        return;
    }
    if (kind == 8 && !walk_track_locked(&g_link.track)) {
        for (unsigned k = 0; k < 24u && !walk_track_locked(&g_link.track); k++) fuzz_link_lock_round();
        walk_track_pick(&g_link.track, walk_plan_pick(g_link.track.plan.pick));
    }
    const uint32_t format = kind == 8 ? WALK_F_ONE8 : rnd(16u);
    const uint32_t pick = rnd(256u);
    const uint32_t dsp_hi = kind == 8 ? (rnd(6u) == 0u ? WALK_DSP_MOD | WALK_DSP_ONLY : WALK_DSP_MOD) : rnd(0x10000u);
    const uint32_t chunks = kind == 8 ? 2u + rnd(3u) : 1u + rnd(WALK_CHUNKS_MAX);
    const uint32_t seq = kind == 8 && g_xfer_p.begun ? g_xfer_p.last_seq + 1u + rnd(2u) : rnd(0x10000u);
    const uint32_t at = kind == 8
                            ? (g_link.track.plan.at < WALK_STREAM_WRAP ? g_link.track.plan.at : rnd(WALK_STREAM_WRAP))
                            : (rnd(7u) == 0 ? rnd(0x10000u) + WALK_STREAM_WRAP : rnd(WALK_STREAM_WRAP));
    walk_rec h, t, b;
    head_rec(&h, format & 0xffu, pick & 0xffu, dsp_hi, seq, at, chunks, rnd(100u));
    if (kind != 8 && rnd(5u) == 0) flip_rec_bytes(&h);
    if (kind == 2 || kind == 3) {
        if (kind == 3) h.w[WALK_H_CHUNKS] = rnd(100u); /* may fail head open */
        uint8_t buf[WALK_REC_BYTES];
        pack_record_xfer(buf, sizeof buf, &h, NULL, 0);
        push_xfer(&g_xfer_p, &g_xfer_w, buf, sizeof buf);
        return;
    }
    if (kind == 9 || kind == 10 || kind == 11 || kind == 12) {
        memset(&g_xfer_p, 0, sizeof g_xfer_p);
        const int save_whole = g_whole;
        g_whole = 1;
        if (kind == 9) {
            const uint32_t pick = h.w[WALK_H_FORMAT] >> 8 & 0xffu;
            const uint32_t dsp = h.w[WALK_H_FORMAT] >> 16 & 0xffu;
            const uint32_t seq = h.w[WALK_H_SEQ];
            const uint32_t at = h.w[WALK_H_AT] < WALK_STREAM_WRAP ? h.w[WALK_H_AT] : rnd(WALK_STREAM_WRAP);
            head_rec(&h, WALK_F_ONE8, pick, dsp, seq, at, 1u, rnd(100u));
            tail_rec(&t, seq, 1u, 1u, 0u, WALK_DSP_IS_ON);
            uint8_t xfb[WALK_REC_BYTES];
            push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0));
            const size_t over = g_xfer_w.room + 64u + (size_t)rnd(2048u);
            uint8_t *junk = malloc(over);
            assert(junk);
            for (size_t i = 0; i < over; i++) junk[i] = rnd_byte();
            push_xfer(&g_xfer_p, &g_xfer_w, junk, over);
            free(junk);
            push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &t, NULL, 0));
        } else if (kind == 10) {
            head_rec(&h, WALK_F_ONE8, rnd(256), 0u, rnd(1000u), rnd(WALK_STREAM_WRAP), 1u, 1u);
            uint8_t xfb[WALK_REC_BYTES];
            push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0));
            uint8_t samples[256];
            for (size_t i = 0; i < sizeof samples; i++) samples[i] = rnd_byte();
            push_xfer(&g_xfer_p, &g_xfer_w, samples, sizeof samples);
            walk_rec junk;
            memset(&junk, 0, sizeof junk);
            junk.w[0] = 0xdeadbeefu;
            walk_rec_seal(&junk);
            push_xfer(&g_xfer_p, &g_xfer_w, (const uint8_t *)&junk, sizeof junk);
        } else if (kind == 12) {
            head_rec(&h, WALK_F_ONE8, rnd(256), 0u, rnd(1000u), rnd(WALK_STREAM_WRAP), 1u, 1u);
            uint8_t xfb[WALK_REC_BYTES];
            push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0));
            tail_rec(&t, h.w[WALK_H_SEQ], 1u, 1u, 0u, WALK_DSP_IS_ON);
            t.w[0] ^= 1u;
            walk_rec_seal(&t);
            push_xfer(&g_xfer_p, &g_xfer_w, (const uint8_t *)&t, sizeof t);
        } else {
            head_rec(&h, WALK_F_ONE8, rnd(256), 0u, rnd(1000u), rnd(WALK_STREAM_WRAP), 1u, 1u);
            uint8_t xfb[WALK_REC_BYTES];
            push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0));
            uint8_t junk[512];
            for (size_t i = 0; i < sizeof junk; i++) junk[i] = rnd_byte();
            push_xfer(&g_xfer_p, &g_xfer_w, junk, sizeof junk);
        }
        g_whole = save_whole;
        return;
    }
    const uint32_t fmt = h.w[WALK_H_FORMAT] & 0xffu;
    const uint32_t each = walk_dsp_bytes(dsp_hi & 0xffu);
    const unsigned nblocks = each ? (kind == 8 ? 1u + rnd(3u) : rnd(4u)) : 0u;
    const uint32_t hdr_chunks = h.w[WALK_H_CHUNKS] >= 1u && h.w[WALK_H_CHUNKS] <= WALK_CHUNKS_MAX ? h.w[WALK_H_CHUNKS] : 1u;
    const int radio_blocks = nblocks > 0u && each > 0u;
    int want_block_whole = radio_blocks && kind != 4 && kind != 5 && kind != 6 && kind != 7 && kind != 9 && walk_rec_ok(&h, WALK_HEAD_MAGIC) && fmt < WALK_F_COUNT &&
                           h.w[WALK_H_CHUNKS] >= 1u && h.w[WALK_H_CHUNKS] <= WALK_CHUNKS_MAX && h.w[WALK_H_AT] < WALK_STREAM_WRAP;
    const uint32_t bytes = walk_sample_bytes(fmt < WALK_F_COUNT ? fmt : WALK_F_ONE8);
    const size_t block_extra = (size_t)nblocks * (each + sizeof b);
    uint32_t sent = kind == 4 ? hdr_chunks + rnd(8u) : rnd(hdr_chunks + 1u);
    uint32_t good = kind == 5 ? sent + rnd(4u) : rnd(sent + 1u);
    if (want_block_whole) sent = hdr_chunks, good = sent;
    if (sent > WALK_CHUNKS_MAX + 8u) sent = WALK_CHUNKS_MAX;
    size_t sample_bytes = (size_t)sent * WALK_CHUNK * bytes;
    if (!want_block_whole && sample_bytes > WALK_WINDOW_BYTES) sample_bytes = (size_t)WALK_CHUNKS_MAX * WALK_CHUNK * bytes;
    if (want_block_whole) {
        const size_t chunk_bytes = (size_t)WALK_CHUNK * bytes;
        const size_t room_samples = WALK_WINDOW_BYTES > block_extra ? WALK_WINDOW_BYTES - block_extra : 0u;
        const uint32_t max_chunks = chunk_bytes && room_samples >= chunk_bytes ? (uint32_t)(room_samples / chunk_bytes) : 0u;
        if (!max_chunks || sent > max_chunks) sent = max_chunks;
        if (sent < 1u) want_block_whole = 0;
        else {
            good = sent;
            sample_bytes = (size_t)sent * chunk_bytes;
            h.w[WALK_H_CHUNKS] = sent;
            seal(&h);
        }
    }
    const size_t body_k = ((sample_bytes + block_extra + 1023u) / 1024u) * 1024u;
    uint8_t *body = calloc(1, body_k + WALK_REC_BYTES);
    assert(body);
    for (size_t i = 0; i < sample_bytes && i < body_k; i++) body[i] = rnd_byte();
    if (kind == 8) {
        fill_iq(body, sample_bytes);
    } else {
        load_vector_once();
        if (g_vec && sample_bytes >= 8192u) {
            const size_t off = (size_t)rnd((uint32_t)(g_vec_n > 16384 ? g_vec_n - 16384 : 1));
            const size_t want = sample_bytes < body_k ? sample_bytes : body_k;
            for (size_t i = 0; i < want; i++) body[i] = (uint8_t)g_vec[(off + i) % g_vec_n]; /* a window may be longer than the vector */
        }
    }
    size_t behind = sample_bytes;
    if (!want_block_whole && rnd(64u) == 0u && g_xfer_p.begun) h.w[WALK_H_SEQ] = g_xfer_p.last_seq + 2u + rnd(8u), seal(&h);
    const uint32_t h_seq = h.w[WALK_H_SEQ];
    const uint32_t h_dsp = h.w[WALK_H_FORMAT] >> 16 & 0xffu;
    for (unsigned i = 0; i < nblocks && each; i++) {
        memset(body + behind, (int)rnd(256), each);
        block_rec(&b, h_seq, h_dsp, i & 3u);
        if (!want_block_whole) {
            if (rnd(4u) == 0) flip_rec_bytes(&b);
            else if (rnd(8u) == 0) b.w[WALK_B_WHAT] ^= 0x100u;
        } else if (kind == 8 && i == 0u && (g_kind8_bad_block_toggle++ & 1u) == 0u) {
            b.w[WALK_B_WHAT] ^= 0x100u; /* valid seal, wrong DSP field: deterministic walk_block_next fail coverage */
            seal(&b);
        }
        memcpy(body + behind + each, &b, sizeof b);
        behind += each + sizeof b;
    }
    const uint32_t block_tail = (uint32_t)(behind - sample_bytes);
    tail_rec(&t, kind == 6 ? h_seq + 1u + rnd(4u) : h_seq, sent, good, block_tail, WALK_DSP_IS_ON);
    if (kind == 7) t.w[WALK_T_SENT] = rnd(4u), seal(&t);
    if (!want_block_whole && rnd(5u) == 0) flip_rec_bytes(&t);
    uint8_t xfb[16384];
    int whole = 0;
    const int save_whole = g_whole;
    if (want_block_whole) {
        g_whole = 1;
        memset(&g_xfer_p, 0, sizeof g_xfer_p);
        g_xfer_w.bytes = g_xfer_w.chunks = g_xfer_w.blocks = 0u;
        h.w[WALK_H_CHUNKS] = sent;
        seal(&h);
        t.w[WALK_T_SEQ] = h_seq;
        t.w[WALK_T_SENT] = sent;
        t.w[WALK_T_GOOD] = good;
        t.w[WALK_T_DSP] = block_tail | (WALK_DSP_IS_ON << 16);
        seal(&t);
    }
    const size_t xn = pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0);
    push_xfer(&g_xfer_p, &g_xfer_w, xfb, xn);
    if (want_block_whole) assert(g_xfer_p.open);
    if ((radio_blocks && kind != 9) || kind == 8) {
        size_t off = 0;
        while (off < sample_bytes) {
            const size_t piece = 1024u * (1u + rnd(4u));
            const size_t n = piece > sample_bytes - off ? sample_bytes - off : piece;
            push_xfer(&g_xfer_p, &g_xfer_w, body + off, n);
            off += n;
        }
        int blocks_ok = 1;
        size_t bo = sample_bytes;
        for (unsigned i = 0; i < nblocks && each; i++) {
            if (!want_block_whole && rnd(6u) == 0) {
                walk_rec got;
                memcpy(&got, body + bo + each, sizeof got);
                flip_rec_bytes(&got);
                memcpy(body + bo + each, &got, sizeof got);
            }
            (void)push_xfer(&g_xfer_p, &g_xfer_w, body + bo, each + sizeof b);
            if (want_block_whole && !g_xfer_p.open) blocks_ok = 0;
            bo += each + sizeof b;
        }
        pack_record_xfer(xfb, sizeof xfb, &t, NULL, 0);
        const int tail_ok = push_xfer(&g_xfer_p, &g_xfer_w, xfb, WALK_REC_BYTES);
        whole = want_block_whole ? blocks_ok && tail_ok : tail_ok;
        if (want_block_whole) {
            g_block_whole_try++;
            if (whole) g_block_whole_ok++;
        }
        if (whole && radio_blocks) {
            size_t at = 0;
            walk_rec br;
            while (walk_block_next(&g_xfer_w, &at, &br) != NULL) (void)br;
        }
        if (whole) (void)walk_link_window(&g_link, &g_xfer_w);
    } else {
        const size_t bn = pack_record_xfer(xfb, sizeof xfb, &t, body, behind);
        if (bn) whole = push_xfer(&g_xfer_p, &g_xfer_w, xfb, bn);
        else {
            push_xfer(&g_xfer_p, &g_xfer_w, body, behind);
            whole = push_xfer(&g_xfer_p, &g_xfer_w, xfb, pack_record_xfer(xfb, sizeof xfb, &t, NULL, 0));
        }
        if (whole) (void)walk_link_window(&g_link, &g_xfer_w);
    }
    g_whole = save_whole;
    free(body);
}

static void fuzz_parse_round(unsigned round) {
    (void)round;
    fuzz_parse_round_kind(rnd(19u)); /* kinds 0–18: generated or mutated headers only */
}

static void deliver_cut_window(void) {
    memset(&g_xfer_p, 0, sizeof g_xfer_p);
    (void)deliver_window(&g_xfer_p, &g_xfer_w, NULL, WALK_F_ONE8, 0u, 0u, 5u, 2000u, 4u, 2u, 1u, rnd(2));
}

/* ---- mock walk_port for walk_feed ---- */

typedef struct {
    pthread_mutex_t lock;
    unsigned first, n;
    struct { uint8_t data[65536]; size_t len; int eof; } q[256];
} mock_port;

static mock_port *mock_port_new(void) {
    mock_port *m = calloc(1, sizeof *m);
    assert(m);
    pthread_mutex_init(&m->lock, NULL);
    return m;
}

static void mock_port_delete(mock_port *m) {
    if (!m) return;
    pthread_mutex_destroy(&m->lock);
    free(m);
}

static void mock_push(mock_port *m, const void *data, size_t n, int eof) {
    const uint8_t *p = data;
    if (n == 0u) {
        if (!eof) return;
        pthread_mutex_lock(&m->lock);
        assert(m->n < 256u);
        const unsigned i = (m->first + m->n++) % 256u;
        m->q[i].len = 0u;
        m->q[i].eof = 1;
        pthread_mutex_unlock(&m->lock);
        return;
    }
    while (n > 0u) {
        pthread_mutex_lock(&m->lock);
        assert(m->n < 256u);
        const unsigned i = (m->first + m->n++) % 256u;
        const size_t cap = sizeof m->q[i].data;
        const size_t len = n > cap ? cap : n;
        if (len) memcpy(m->q[i].data, p, len);
        m->q[i].len = len;
        m->q[i].eof = eof && len == n;
        pthread_mutex_unlock(&m->lock);
        p += len;
        n -= len;
    }
}

static int mock_read(void *ctx, const uint8_t **data, int ms) {
    (void)ms;
    mock_port *m = ctx;
    pthread_mutex_lock(&m->lock);
    if (!m->n) {
        pthread_mutex_unlock(&m->lock);
        return 0;
    }
    static uint8_t now[65536];
    const unsigned i = m->first;
    memcpy(now, m->q[i].data, m->q[i].len);
    const size_t len = m->q[i].len;
    const int eof = m->q[i].eof;
    m->first = (m->first + 1u) % 256u;
    m->n--;
    pthread_mutex_unlock(&m->lock);
    *data = now;
  return eof && !len ? -1 : (int)len;
}

static int mock_write(void *ctx, const void *data, size_t n) {
    mock_port *m = ctx;
    if (n < 16u) return 0;
    const uint32_t *w = data;
    if (w[0] != FPVS_MAGIC || w[1] != FPVS_CMD_STREAM) return 0;
    if (w[2] == WALK_OP_STOP) return 0;
    if (w[2] == WALK_OP_START) {
        uint32_t ans[4] = { FPVS_MAGIC, FPVS_CMD_STREAM, 0u, 0u };
        mock_push(m, ans, sizeof ans, 0);
    }
    return 0;
}

static void mock_close(void *ctx) {
    mock_port *m = ctx;
    mock_push(m, NULL, 0, 1);
}

static void fuzz_feed_fail_round(void) {
    mock_port *mp = mock_port_new();
    mock_push(mp, NULL, 0, 1);
    const walk_port port = { .ctx = mp, .read = mock_read, .write = mock_write, .close = mock_close };
    const walk_plan plan = { .id = 1u, .format = WALK_F_PAIR8, .pick = 0u, .at = WALK_AT_NOW, .period = 160452u, .chunks = 4u };
    uint32_t status = 0u;
    assert(!walk_feed_open(&port, &plan, 1u, &status));
    mock_port_delete(mp);
}

static void fuzz_feed_ok_round(void) {
    mock_port *mp = mock_port_new();
    const walk_port port = { .ctx = mp, .read = mock_read, .write = mock_write, .close = mock_close };
    const walk_plan plan = { .id = 1u, .format = WALK_F_PAIR8, .pick = 0u, .at = WALK_AT_NOW, .period = 160452u, .chunks = 8u };
    uint32_t status = 0xffffu;
    walk_feed *f = walk_feed_open(&port, &plan, 1u, &status);
    if (!f) {
        mock_port_delete(mp);
        return;
    }
    walk_rec h, t;
    head_rec(&h, WALK_F_PAIR8, 0u, 0u, 0u, 1000u, 2u, 1u);
    tail_rec(&t, 0u, 2u, 2u, 0u, WALK_DSP_IS_ON);
    uint8_t body[2u * WALK_CHUNK * 4u + 64u];
    memset(body, 0, sizeof body - 64u);
    pack_record_xfer(body, sizeof body, &h, NULL, 0);
    mock_push(mp, body, WALK_REC_BYTES, 0);
    pack_record_xfer(body, sizeof body, &t, body, 2u * WALK_CHUNK * 4u);
    mock_push(mp, body, 2u * WALK_CHUNK * 4u + WALK_REC_BYTES, 0);
    walk_window *w = walk_feed_next(f, 800);
    if (w) walk_feed_done(f, w);
    walk_feed_stop(f);
    walk_feed_close(f);
    mock_port_delete(mp);
}

static void mock_push_window(mock_port *mp, uint32_t format, uint32_t seq, uint32_t at, uint32_t chunks, uint32_t plan) {
    walk_rec h, t;
    head_rec(&h, format, rnd(256u), 0u, seq, at, chunks, plan);
    tail_rec(&t, seq, chunks, chunks, 0u, WALK_DSP_IS_ON);
    const size_t body_n = (size_t)chunks * WALK_CHUNK * walk_sample_bytes(format);
    uint8_t xfb[WALK_REC_BYTES];
    const size_t hn = pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0);
    mock_push(mp, xfb, hn, 0);
    if (body_n) {
        uint8_t *body = calloc(1, body_n);
        assert(body);
        mock_push(mp, body, body_n, 0);
        free(body);
    }
    mock_push(mp, xfb, pack_record_xfer(xfb, sizeof xfb, &t, NULL, 0), 0);
}

static void fuzz_feed_drop_round(void) {
    mock_port *mp = mock_port_new();
    const walk_port port = { .ctx = mp, .read = mock_read, .write = mock_write, .close = mock_close };
    const walk_plan plan = { .id = 1u, .format = WALK_F_ONE8, .pick = 0u, .at = WALK_AT_NOW, .period = 160452u, .chunks = 1u };
    uint32_t status = 0xffffu;
    walk_feed *f = walk_feed_open(&port, &plan, 0u, &status);
    if (!f) {
        mock_port_delete(mp);
        return;
    }
    mock_push_window(mp, WALK_F_ONE8, 0u, 1000u, 1u, plan.id);
    walk_window *held = walk_feed_next(f, 2000);
    assert(held);
    mock_push_window(mp, WALK_F_ONE8, 1u, 1100u, 1u, plan.id);
    (void)walk_feed_next(f, 2000);
    walk_feed_stop(f);
    walk_feed_close(f);
    mock_port_delete(mp);
}

static void coverage_block_next_fail(void) {
    walk_window w;
    walk_rec h, t, b;
    memset(&w, 0, sizeof w);
    w.room = WALK_WINDOW_BYTES;
    w.data = calloc(1, w.room);
    assert(w.data);
    head_rec(&h, WALK_F_ONE8, 0u, WALK_DSP_MOD, 9u, 8000u, 1u, 1u);
    tail_rec(&t, 9u, 1u, 1u, (uint32_t)sizeof b, WALK_DSP_IS_ON);
    const uint32_t each = walk_dsp_bytes(WALK_DSP_MOD);
    memset(w.data, 0, each);
    block_rec(&b, 9u, WALK_DSP_MOD + 1u, 0u); /* wrong modulation in block */
    memcpy(w.data + each, &b, sizeof b);
    w.head = h;
    w.tail = t;
    w.bytes = WALK_CHUNK * 2u + sizeof b;
    w.blocks = sizeof b;
    size_t at = 0;
    walk_rec r;
    assert(!walk_block_next(&w, &at, &r));
    free(w.data);
}

/* DSP blocks on their own transfers; the tail is separate. A coherent window must complete. */
static void coverage_radio_block_whole(void) {
    walk_parser p;
    walk_window w;
    memset(&p, 0, sizeof p);
    memset(&w, 0, sizeof w);
    w.room = WALK_WINDOW_BYTES;
    w.data = malloc(w.room);
    assert(w.data);
    walk_rec h, t, b;
    const uint32_t dsp = WALK_DSP_MOD;
    const uint32_t each = walk_dsp_bytes(dsp);
    head_rec(&h, WALK_F_ONE8, 0u, dsp, 11u, 20000u, 2u, 1u);
    const size_t samples = 2u * WALK_CHUNK * 2u;
    const size_t block_n = (size_t)each + sizeof b;
    uint8_t *body = calloc(1, samples + block_n);
    assert(body);
    fill_iq(body, samples);
    memset(body + samples, 0, each);
    block_rec(&b, 11u, dsp, 0u);
    memcpy(body + samples + each, &b, sizeof b);
    tail_rec(&t, 11u, 2u, 2u, (uint32_t)block_n, WALK_DSP_IS_ON);
    uint8_t buf[WALK_REC_BYTES];
    assert(!walk_parse(&p, &w, buf, pack_record_xfer(buf, sizeof buf, &h, NULL, 0)));
    assert(!walk_parse(&p, &w, body, samples));
    assert(!walk_parse(&p, &w, body + samples, block_n));
    assert(walk_parse(&p, &w, buf, pack_record_xfer(buf, sizeof buf, &t, NULL, 0)) == 1);
    free(body);
    free(w.data);
}

static void coverage_block_record(void) {
    walk_parser p;
    walk_window w;
    memset(&p, 0, sizeof p);
    memset(&w, 0, sizeof w);
    w.room = WALK_WINDOW_BYTES;
    w.data = malloc(w.room);
    const uint32_t each = walk_dsp_bytes(WALK_DSP_MOD);
    const size_t samples = WALK_CHUNK * 2u, block_n = (size_t)each + sizeof(walk_rec);
    uint8_t *body = calloc(1, samples > block_n ? samples : block_n);
    assert(w.data && body);
    walk_rec h, t, b, got;
    head_rec(&h, WALK_F_ONE8, 0u, WALK_DSP_MOD, 7u, 100u, 1u, 1u);
    block_rec(&b, 7u, WALK_DSP_MOD, 2u);
    tail_rec(&t, 7u, 1u, 1u, (uint32_t)block_n, WALK_DSP_IS_ON);
    assert(!walk_parse(&p, &w, (const uint8_t *)&h, sizeof h));
    assert(!walk_parse(&p, &w, body, samples));
    memcpy(body + each, &b, sizeof b);
    assert(!walk_parse(&p, &w, body, block_n));
    assert(walk_parse(&p, &w, (const uint8_t *)&t, sizeof t) == 1);
    assert(!p.broken && w.blocks == block_n && w.bytes == samples + block_n);
    size_t at = 0;
    assert(walk_block_next(&w, &at, &got) == w.data + samples && at == block_n && !memcmp(&got, &b, sizeof b));
    assert(!walk_block_next(&w, &at, &got));
    free(body);
    free(w.data);
}

static void fuzz_scripted_setup(void) {
    fuzz_parse_round_kind(18);
    fuzz_parse_round_kind(19);
    fuzz_parse_round_kind(20);
    fuzz_parse_round_kind(21);
    fuzz_parse_round_kind(22);
    fuzz_parse_round_kind(23);
    deliver_cut_window();
    fuzz_radio_block_whole_round();
    fuzz_feed_fail_round();
    fuzz_feed_ok_round();
    coverage_block_next_fail();
    for (unsigned k = 0; k < 24u && !walk_track_locked(&g_link.track); k++) fuzz_link_lock_round();
    walk_track_pick(&g_link.track, walk_plan_pick(g_link.track.plan.pick));
}

static void coverage_deep_paths(void) {
    coverage_radio_block_whole();
    coverage_block_record();
    coverage_block_next_fail();
    for (unsigned k = 0; k < 18u; k++) fuzz_parse_round_kind(k);
    for (unsigned i = 0; i < 12u; i++) fuzz_link_lock_round();
    fuzz_radio_block_whole_round();
    fuzz_dsp_only_round();
    deliver_cut_window();
    fuzz_feed_fail_round();
    fuzz_feed_drop_round();
    fuzz_feed_ok_round();
}

static void fuzz_feed_round(unsigned round) {
    (void)round;
    if (rnd(5u) == 0u) {
        fuzz_feed_fail_round();
        return;
    }
    if (rnd(9u) == 0u) {
        fuzz_feed_drop_round();
        return;
    }
    mock_port *mp = mock_port_new();
    const walk_port port = { .ctx = mp, .read = mock_read, .write = mock_write, .close = mock_close };
    const uint32_t format = rnd(2u) ? WALK_F_PAIR8 : WALK_F_ONE8;
    const size_t sb = walk_sample_bytes(format);
    const uint32_t slot_chunks = (uint32_t)((65536u - WALK_REC_BYTES) / (WALK_CHUNK * sb));
    uint32_t plan_chunks = 2u + rnd(7u);
    if (plan_chunks > slot_chunks) plan_chunks = slot_chunks;
    if (plan_chunks < 1u) plan_chunks = 1u;
    const walk_plan plan = { .id = 1u, .format = format, .pick = 0u, .at = WALK_AT_NOW, .period = 160452u, .chunks = plan_chunks };
    const unsigned keep = 1u + rnd(2u);
    uint32_t status = 0xffffu;
    walk_feed *f = walk_feed_open(&port, &plan, keep, &status);
    if (!f) {
        mock_port_delete(mp);
        return;
    }

    uint32_t seq = rnd(128u);
    uint32_t at = 1000u + rnd(5000u);
    const unsigned windows = 2u + rnd(4u);
    for (unsigned i = 0; i < windows; i++) {
        uint32_t chunks = 1u + rnd(plan.chunks);
        if (chunks > slot_chunks) chunks = slot_chunks;
        uint32_t good = chunks;
        if (chunks > 1u && rnd(4u) == 0u) good--;
        walk_rec h, t;
        head_rec(&h, format, rnd(256u), 0u, seq, at, chunks, plan.id);
        if (rnd(6u) == 0u) flip_rec_bytes(&h);
        tail_rec(&t, seq, chunks, good, 0u, WALK_DSP_IS_ON);
        if (rnd(6u) == 0u) flip_rec_bytes(&t);

        const size_t body_n = (size_t)chunks * WALK_CHUNK * sb;
        uint8_t xfb[WALK_REC_BYTES];
        const size_t hn = pack_record_xfer(xfb, sizeof xfb, &h, NULL, 0);
        mock_push(mp, xfb, hn, 0);
        if (body_n) {
            uint8_t *body = malloc(body_n);
            assert(body);
            for (size_t k = 0; k < body_n; k++) body[k] = rnd_byte();
            mock_push(mp, body, body_n, 0);
            free(body);
        }
        mock_push(mp, xfb, pack_record_xfer(xfb, sizeof xfb, &t, NULL, 0), 0);

        seq += 1u + rnd(3u);
        at = walk_add(at, 500u + rnd(2000u));
    }
    for (unsigned i = 0; i < windows; i++) {
        walk_window *w = walk_feed_next(f, 2000);
        if (w) walk_feed_done(f, w);
    }
    walk_feed_stop(f);
    walk_feed_close(f);
    mock_port_delete(mp);
}

static void regression_tail_seq_mismatch(void) {
    walk_parser p;
    walk_window w;
    memset(&p, 0, sizeof p);
    memset(&w, 0, sizeof w);
    w.room = WALK_WINDOW_BYTES;
    w.data = malloc(w.room);
    walk_rec h, t;
    head_rec(&h, WALK_F_ONE8, 0u, 0u, 3u, 500u, 1u, 1u);
    tail_rec(&t, 4u, 1u, 1u, 0u, 0);
    uint8_t buf[WALK_CHUNK * 2u + WALK_REC_BYTES];
    const size_t hn = pack_record_xfer(buf, sizeof buf, &h, NULL, 0);
    assert(hn == WALK_REC_BYTES);
    walk_parse(&p, &w, buf, hn);
    const size_t tn = pack_record_xfer(buf, sizeof buf, &t, buf, WALK_CHUNK * 2u);
    assert(tn == WALK_CHUNK * 2u + WALK_REC_BYTES);
    walk_parse(&p, &w, buf, tn);
    assert(p.broken);
    free(w.data);
}

static void regression_header_pick_oob(void) {
    walk_link link;
    assert(walk_link_open(&link, WALK_F_PAIR8, 0u, &g_fuzz_ops, &(walk_sink){ 0 }) == 0);
    link.use_dsp = 1;
    walk_parser p;
    walk_window w;
    memset(&p, 0, sizeof p);
    memset(&w, 0, sizeof w);
    w.room = WALK_WINDOW_BYTES;
    w.data = malloc(w.room);
    assert(w.data);
    walk_rec h, t;
    head_rec(&h, WALK_F_PAIR8, 0xffu, 0u, 2u, 5000u, WALK_BURST_CHUNKS, link.track.plan.id);
    tail_rec(&t, 2u, WALK_BURST_CHUNKS, WALK_BURST_CHUNKS, 0u, WALK_DSP_IS_ON);
    const size_t sample_n = (size_t)WALK_BURST_CHUNKS * WALK_CHUNK * 4u;
    uint8_t *samples = calloc(1, sample_n);
    assert(samples);
    fill_iq(samples, sample_n);
    uint8_t buf[WALK_WINDOW_BYTES + WALK_REC_BYTES];
    walk_parse(&p, &w, buf, pack_record_xfer(buf, sizeof buf, &h, NULL, 0));
    walk_parse(&p, &w, samples, sample_n);
    assert(walk_parse(&p, &w, buf, pack_record_xfer(buf, sizeof buf, &t, NULL, 0)) == 1);
    (void)walk_link_window(&link, &w);
    free(samples);
    free(w.data);
    walk_link_close(&link);
}

static void regression_block_past_room(void) {
    walk_parser p;
    walk_window w;
    memset(&p, 0, sizeof p);
    memset(&w, 0, sizeof w);
    w.room = WALK_CHUNK * 2u + sizeof(walk_rec) * 3u;
    w.data = malloc(w.room);
    walk_rec h, t, b;
    head_rec(&h, WALK_F_ONE8, 0u, WALK_DSP_MOD, 0u, 0u, 1u, 1u);
    tail_rec(&t, 0u, 1u, 1u, sizeof b, 0);
    block_rec(&b, 0u, WALK_DSP_MOD, 0u);
    const uint32_t each = walk_dsp_bytes(WALK_DSP_MOD);
    const size_t block_n = (size_t)each + sizeof b;
    const size_t overflow_n = WALK_CHUNK * 2u + WALK_REC_BYTES;
    const size_t buf_n = block_n > overflow_n ? block_n : overflow_n;
    uint8_t *buf = calloc(1, buf_n);
    assert(buf);
    walk_parse(&p, &w, buf, pack_record_xfer(buf, buf_n, &h, NULL, 0));
    memset(buf, 0, block_n);
    memcpy(buf + each, &b, sizeof b);
    walk_parse(&p, &w, buf, block_n);
    /* overflow body before tail */
    walk_parse(&p, &w, buf, overflow_n);
    assert(p.broken);
    free(buf);
    free(w.data);
}

#define NEED(H) assert((H) && "fuzz never reached " #H)
#define NEED_RAND(F) assert((h)->F > (z)->F && "fuzz random rounds never reached " #F)
#define WALK_TRANSFER_HIT_FIELDS(X)                                                                                                                         \
    X(parse_stream_end) X(parse_body_no_open) X(parse_overflow) X(parse_bad_over) X(parse_body) X(parse_partial) X(parse_tail) X(parse_block)            \
        X(parse_bad_rec) X(parse_head) X(complete_broken) X(complete_lost) X(complete_turns) X(complete_cut) X(complete_ok) X(block_next_ok)             \
            X(block_next_fail) X(link_window) X(link_unpack) X(link_push_iq) X(feed_begin_ok) X(feed_begin_fail) X(feed_whole) X(feed_dropped)           \
                X(feed_reader_end) X(link_dsp_only) X(link_dsp_try) X(link_dsp_switch)

static void fuzz_hit_add_delta(walk_transfer_fuzz_hit *sum, const walk_transfer_fuzz_hit *before, const walk_transfer_fuzz_hit *after) {
#define ADD_FIELD(F) sum->F += after->F - before->F;
    WALK_TRANSFER_HIT_FIELDS(ADD_FIELD);
#undef ADD_FIELD
}

static void on_alarm(int sig) {
    (void)sig;
    _exit(124);
}

static void assert_random_deep_paths(const walk_transfer_fuzz_hit *h, const walk_transfer_fuzz_hit *z) {
    NEED_RAND(parse_stream_end);
    NEED_RAND(parse_body_no_open);
    NEED_RAND(parse_overflow);
    NEED_RAND(parse_bad_over);
    NEED_RAND(parse_body);
    NEED_RAND(parse_partial);
    NEED_RAND(parse_tail);
    NEED_RAND(parse_block);
    NEED_RAND(parse_bad_rec);
    NEED_RAND(parse_head);
    NEED_RAND(complete_broken);
    NEED_RAND(complete_lost);
    NEED_RAND(complete_turns);
    NEED_RAND(complete_cut);
    NEED_RAND(complete_ok);
    NEED_RAND(block_next_ok);
    NEED_RAND(block_next_fail);
    NEED_RAND(link_window);
    NEED_RAND(link_unpack);
    NEED_RAND(link_push_iq);
    NEED_RAND(feed_begin_ok);
    NEED_RAND(feed_begin_fail);
    NEED_RAND(feed_whole);
    NEED_RAND(feed_dropped);
    NEED_RAND(feed_reader_end);
    NEED_RAND(link_dsp_only);
    NEED_RAND(link_dsp_try);
    NEED_RAND(link_dsp_switch);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(540u);
    const unsigned rounds = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 0) : ROUNDS_DEFAULT;
    g_xfer_w.room = WALK_WINDOW_BYTES;
    g_xfer_w.data = malloc(g_xfer_w.room);
    assert(g_xfer_w.data);
    load_vector_once();
    assert(walk_link_open(&g_link, WALK_F_QUAD8, 0u, &g_fuzz_ops, &(walk_sink){ 0 }) == 0);
    g_link.use_dsp = 1;

    static const uint64_t seeds[SEEDS] = { 0xa0761d6478bd642full, 0xe7037ed1a0b428dbull, 0x8ebcd6a0180bf6bbull };
    g_s = seeds[0];
    regression_tail_seq_mismatch();
    regression_block_past_room();
    coverage_deep_paths();
    regression_header_pick_oob();

    for (unsigned s = 0; s < SEEDS; s++) {
        g_s = seeds[s];
        walk_transfer_fuzz_hit_reset();
        g_block_whole_try = g_block_whole_ok = 0u;
        for (unsigned i = 0; i < 8u; i++) fuzz_link_lock_round();
        walk_track_pick(&g_link.track, walk_plan_pick(g_link.track.plan.pick));
        walk_transfer_fuzz_hit_reset();
        memset(&g_xfer_p, 0, sizeof g_xfer_p);
        fuzz_scripted_setup();
        walk_transfer_fuzz_hit fuzz_rand = { 0 };
#define COUNT_RAND_HITS(CALL)                                                                                           \
    do {                                                                                                                 \
        const walk_transfer_fuzz_hit *_before_p = walk_transfer_fuzz_hits();                                            \
        assert(_before_p);                                                                                               \
        const walk_transfer_fuzz_hit _before = *_before_p;                                                               \
        CALL;                                                                                                            \
        const walk_transfer_fuzz_hit *_after_p = walk_transfer_fuzz_hits();                                             \
        assert(_after_p);                                                                                                \
        fuzz_hit_add_delta(&fuzz_rand, &_before, _after_p);                                                              \
    } while (0)
        for (unsigned r = 0; r < rounds; r++) {
            if (rnd(16u) == 0u) {
                for (unsigned k = 0; k < 24u && !walk_track_locked(&g_link.track); k++) fuzz_link_lock_round();
                walk_track_pick(&g_link.track, walk_plan_pick(g_link.track.plan.pick));
            }
            else if (rnd(10u) == 0u) COUNT_RAND_HITS(fuzz_feed_round(r));
            else if (r % 17u == 0u) COUNT_RAND_HITS(fuzz_parse_round_kind(8));
            else COUNT_RAND_HITS(fuzz_parse_round(r));
        }
        const walk_transfer_fuzz_hit zero = { 0 };
        const walk_transfer_fuzz_hit *h = walk_transfer_fuzz_hits();
        assert(h);
        assert_random_deep_paths(&fuzz_rand, &zero);
        assert(g_block_whole_try > 0u && g_block_whole_ok == g_block_whole_try);
#undef COUNT_RAND_HITS
    }

    const walk_transfer_fuzz_hit *h = walk_transfer_fuzz_hits();
    assert(h);
    printf("walk_link_fuzz: parse end %u noopen %u overflow %u badover %u body %u part %u tail %u block %u bad %u head %u\n", h->parse_stream_end,
           h->parse_body_no_open, h->parse_overflow, h->parse_bad_over, h->parse_body, h->parse_partial, h->parse_tail, h->parse_block,
           h->parse_bad_rec, h->parse_head);
    printf("walk_link_fuzz: complete ok %u broken %u lost %u turns %u cut %u block ok %u fail %u\n", h->complete_ok, h->complete_broken,
           h->complete_lost, h->complete_turns, h->complete_cut, h->block_next_ok, h->block_next_fail);
    printf("walk_link_fuzz: link win %u dsp_only %u unpack %u push %u try %u switch %u feed ok %u fail %u whole %u drop %u end %u\n",
           h->link_window, h->link_dsp_only, h->link_unpack, h->link_push_iq, h->link_dsp_try, h->link_dsp_switch, h->feed_begin_ok,
           h->feed_begin_fail, h->feed_whole, h->feed_dropped, h->feed_reader_end);

    walk_link_close(&g_link);
    free(g_xfer_w.data);
    free(g_vec);
    puts("walk_link_fuzz: ok");
    return 0;
}