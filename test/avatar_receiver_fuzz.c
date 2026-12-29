/*
 * avatar_receiver_fuzz.c — deterministic ASan/UBSan fuzz of walk_receiver_radio() (service/avatar_receiver.c) and the receive path it drives.
 *
 * Structured rounds mix valid sim bursts with video in them, hostile IQ timing, and corrupt DSP blocks. Fixed scenarios must reach every counter of
 * avatar_receiver.c, and the random rounds the deep ones again by themselves. A picture that is said to be a whole key picture must be a piece of the video sent.
 *
 * avatar_receiver_fuzz [ROUNDS]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#undef NDEBUG
#include "avatar_dsp.h"
#include "avatar_receiver_fuzz.h"
#include "avatar_sim.h"
#include "walk_receiver.h"
#include "walk_stream.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ROUNDS_DEFAULT 2000u
#define SEEDS 3

enum { RX_ROOM = 3u * AVATAR_BURST, IQ_PAD = RX_ROOM + 512u };

static uint32_t g_rng;
static unsigned g_telem, g_units, g_keys;
static int32_t g_quality;

static uint32_t rnd32(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static uint32_t rnd(uint32_t n) {
    const uint32_t v = rnd32();
    return n ? v % n : 0u;
}

static uint32_t tick_of(uint64_t sample) { return (uint32_t)(sample * 192u / 35u); }

static void on_telem(void *c, const walk_telemetry *t) {
    (void)c;
    g_quality = t->quality;
    g_telem++;
}

/* The video that is sent, over and over: its bytes twice in a row, so that every piece of it is in one place */
static uint8_t *g_video;
static size_t g_video_n, g_video_at;
static uint8_t g_video_seq;

static void video_load(void) {
    FILE *f = fopen("test/data/testsrc-720p.h265", "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    const long n = ftell(f);
    rewind(f);
    assert(n > 0);
    g_video_n = (size_t)n;
    g_video = malloc(2u * g_video_n);
    assert(g_video && fread(g_video, 1, g_video_n, f) == g_video_n);
    fclose(f);
    memcpy(g_video + g_video_n, g_video, g_video_n);
}

static void on_au(void *c, const uint8_t *p, size_t n, int k) {
    (void)c;
    uint8_t *own = malloc(n); /* exactly as long as said, so that all of it is read */
    assert(n && own);
    memcpy(own, p, n);
    g_units++;
    if (k) {
        g_keys++;
        assert(memmem(g_video, 2u * g_video_n, own, n));
    }
    free(own);
}

/* The next pieces of the video in a burst's blocks, as the VTX has them: parts of 288 bytes, 8 of them the block's number and what is in it */
static void video_put(sim_burst *b) {
    const size_t room = (size_t)avatar_mod_words(b->mod) / 2u * 280u;
    for (int k = 0; k < AVATAR_BLOCKS; k++, g_video_seq++) {
        for (size_t p = 0; p < room / 280u; p++) {
            const uint8_t head[8] = { g_video_seq, (uint8_t)(room >> 8), (uint8_t)room, 0, 0, 0, 0, 0x5a };
            memcpy(b->data[k] + 288u * p, head, 8);
            memcpy(b->data[k] + 288u * p + 8u, g_video + g_video_at, 280u);
            g_video_at = (g_video_at + 280u) % g_video_n;
        }
    }
}

static void on_osd(void *c, const walk_osd_screen *s) {
    (void)c;
    (void)s;
}

static int16_t *iq_exact(size_t samples, void (*fill)(int16_t *, size_t, void *), void *arg) {
    int16_t *iq = malloc(samples * 2u * sizeof(int16_t));
    assert(iq);
    if (fill) fill(iq, samples, arg);
    else
        for (size_t i = 0; i < samples * 2u; i++) iq[i] = (int16_t)((int)rnd(65536) - 32768);
    return iq;
}

static void fill_sim(int16_t *iq, size_t samples, void *arg) {
    const avatar_ci16 *x = arg;
    for (size_t i = 0; i < samples; i++) {
        iq[2 * i] = x[i].i;
        iq[2 * i + 1] = x[i].q;
    }
}

static int push_chunk(void *rx, const walk_receiver_ops *ops, uint8_t ant, uint64_t at, const int16_t *iq, size_t n) {
    if (!n) return 0;
    const walk_iq pkt = { .iq = iq, .samples = n, .rate_hz = AVATAR_RATE_HZ, .tick = tick_of(at), .antenna = ant };
    return ops->push_iq(rx, &pkt);
}

static void push_ok(void *rx, const walk_receiver_ops *ops, uint8_t ant, uint64_t at, const int16_t *iq, size_t n) {
    assert(push_chunk(rx, ops, ant, at, iq, n) == 0);
}

static walk_rec *rec_at(uint8_t *buf, uint32_t body_bytes) {
    return (walk_rec *)(buf + body_bytes);
}

static uint32_t pair_mask(uint32_t pairs) {
    if (!pairs) return 0u;
    if (pairs >= 32u) return 0xffffffffu;
    return (1u << pairs) - 1u;
}

static void fill_bytes(uint8_t *buf, size_t n) {
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)rnd(256u);
}

static void seal_rec(walk_rec *r, uint32_t dsp_nyb, unsigned block, uint32_t flags, uint64_t good, uint32_t done, uint32_t passes) {
    memset(r, 0, sizeof *r);
    r->w[WALK_B_MAGIC] = WALK_BLOCK_MAGIC;
    r->w[WALK_B_WHAT] = (block & 3u) | (dsp_nyb << 8) | (flags << 16);
    r->w[WALK_B_GOOD] = (uint32_t)good;
    r->w[WALK_B_GOOD_2] = (uint32_t)(good >> 32);
    r->w[WALK_B_DONE] = done;
    r->w[WALK_B_PASSES] = passes;
    walk_rec_seal(r);
}

static void seal_tail(uint8_t *buf, size_t len, uint32_t dsp_nyb, unsigned block, uint32_t flags, uint64_t good, uint32_t done, uint32_t passes) {
    assert(len >= sizeof(walk_rec));
    walk_rec r;
    seal_rec(&r, dsp_nyb, block, flags, good, done, passes);
    memcpy(buf + len - sizeof(r), &r, sizeof(r));
}

static size_t seal_dsp(uint8_t *buf, size_t cap, uint32_t dsp_nyb, unsigned block, uint32_t flags, uint64_t good, uint32_t done, uint32_t passes) {
    const uint32_t body = walk_dsp_bytes(dsp_nyb);
    if (!body || body + sizeof(walk_rec) > cap) return 0;
    fill_bytes(buf, body);
    seal_rec(rec_at(buf, body), dsp_nyb, block, flags, good, done, passes);
    return body + sizeof(walk_rec);
}

/* Of which window the block is, and where the burst's start signal was in it */
static void burst_of(uint8_t *buf, size_t len, uint32_t seq, uint32_t start) {
    walk_rec *r = rec_at(buf, (uint32_t)(len - sizeof(walk_rec)));
    r->w[WALK_B_SEQ] = seq;
    r->w[WALK_B_START] = start;
    walk_rec_seal(r);
}

static void push_dsp(void *rx, const walk_receiver_ops *ops, uint8_t *pkt, size_t len, uint32_t tick) {
    const walk_dsp_result r = { .type = WALK_DSP_AVATAR, .data = pkt, .len = len, .tick = tick };
    (void)ops->push_dsp(rx, &r);
}

static void sim_one_burst(void *rx, const walk_receiver_ops *ops, uint64_t *at, int ants, double snr, int partial) {
    static cpx *out[2];
    static avatar_ci16 *x[AVATAR_ANTS];
    static sim_burst b;
    if (!out[0]) {
        for (int q = 0; q < 2; q++) out[q] = calloc(AVATAR_BURST, sizeof(*out[q]));
        for (int a = 0; a < AVATAR_ANTS; a++) x[a] = calloc(IQ_PAD, sizeof(*x[a]));
    }
    sim_rng sr = { g_rng, 0, 0 };
    memset(&b, 0, sizeof b);
    b.mod = (avatar_mod)(AVATAR_QPSK + rnd(3));
    b.ports = 1 + (int)rnd(2);
    sim_random(&b, &sr);
    if (rnd(4u)) video_put(&b); /* else noise in good words */
    sim_send(&b, &sr, out);
    sim_path way;
    sim_path_plain(&way, snr);
    way.at = 4000 + (int)rnd(8000);
    sim_receive(&way, b.ports, out, &sr, ants, x, IQ_PAD);
    const size_t want = partial ? (size_t)(AVATAR_BURST / 2u + rnd(4096u)) : IQ_PAD;
    const size_t use = want < IQ_PAD ? want : IQ_PAD;
    for (int a = 0; a < ants; a++) {
        int16_t *iq = iq_exact(use, fill_sim, x[a]);
        for (size_t off = 0; off < use;) {
            const size_t n = use - off < 4096u ? use - off : 4096u;
            push_ok(rx, ops, (uint8_t)a, *at + off, iq + 2 * off, n);
            off += n;
        }
        free(iq);
    }
    *at += use;
}

static void scenario_rejects(void *rx, const walk_receiver_ops *ops) {
    int16_t one[2] = { 0, 0 };
    const walk_iq bad_rate = { .iq = one, .samples = 1, .rate_hz = 1, .tick = 0, .antenna = 0 };
    assert(ops->push_iq(rx, &bad_rate) < 0);
    const walk_iq bad_ant = { .iq = one, .samples = 1, .rate_hz = AVATAR_RATE_HZ, .tick = 0, .antenna = 9 };
    assert(ops->push_iq(rx, &bad_ant) < 0);

    uint8_t tiny[8];
    const walk_dsp_result t1 = { .type = 1, .data = tiny, .len = sizeof tiny, .tick = 0 };
    assert(ops->push_dsp(rx, &t1) < 0);
    const walk_dsp_result t2 = { .type = WALK_DSP_AVATAR, .data = tiny, .len = 4, .tick = 0 };
    assert(ops->push_dsp(rx, &t2) < 0);
}

static void scenario_gap_and_room(void *rx, const walk_receiver_ops *ops) {
    uint64_t at = 1000u;
    for (unsigned i = 0; i < 32u; i++) {
        const size_t n = 8000u + rnd(4000u);
        int16_t *iq = iq_exact(n, NULL, NULL);
        push_ok(rx, ops, (uint8_t)(i & 3u), at, iq, n);
        free(iq);
        at += n;
    }
    at += (uint64_t)IQ_PAD * 3u;
    int16_t *iq = iq_exact(100u, NULL, NULL);
    push_ok(rx, ops, 0, at, iq, 100u);
    free(iq);
}

static void scenario_late_and_zero(void *rx, const walk_receiver_ops *ops) {
    uint64_t at = 50000u;
    int16_t *iq = iq_exact(2000u, NULL, NULL);
    push_ok(rx, ops, 0, at + 1000u, iq, 2000u);
    push_ok(rx, ops, 0, at, iq, 500u);
    push_ok(rx, ops, 0, at + 3000u, iq + 1000, 400u);
    free(iq);
}

/* Ensure whole-packet late skip and return 0 are both exercised. */
static void scenario_late_whole_skip(void *rx, const walk_receiver_ops *ops) {
    int16_t iq[4] = { 1, 2, 3, 4 };
    const walk_iq pkt = { .iq = iq, .samples = 1, .rate_hz = AVATAR_RATE_HZ, .tick = 0, .antenna = 0 };
    assert(ops->push_iq(rx, &pkt) == 0);
    const walk_iq late = { .iq = iq, .samples = 2, .rate_hz = AVATAR_RATE_HZ, .tick = 0, .antenna = 0 };
    assert(ops->push_iq(rx, &late) == 0);
}

static void scenario_dsp_malformed(void *rx, const walk_receiver_ops *ops) {
    static uint8_t buf[WALK_BLOCKS_MAX];
    const uint32_t mods[] = { 1u, 2u, 3u };
    for (unsigned i = 0; i < 12u; i++) {
        const uint32_t m = mods[i % 3u];
        const uint32_t pairs = walk_dsp_bytes(m) / AVATAR_DSP_PAIR;
        const uint32_t done = pair_mask(pairs);
        const size_t full = seal_dsp(buf, sizeof buf, m, i & 3u, 0u, ~0ull, done, 0u);
        assert(full);
        if (i == 3u) buf[full - 4u] ^= 0xffu;
        if (i == 4u) buf[0] ^= 1u;
        if (i == 5u) {
            const size_t short_len = full - 10u;
            seal_tail(buf, short_len, m, i & 3u, 0u, ~0ull, done, 0u);
            push_dsp(rx, ops, buf, short_len, tick_of(90000u + i));
        }
        else if (i == 6u) {
            walk_rec *r = rec_at(buf, walk_dsp_bytes(m));
            r->w[WALK_B_WHAT] = (r->w[WALK_B_WHAT] & 0xffff00ffu);
            walk_rec_seal(r);
            push_dsp(rx, ops, buf, full, tick_of(90000u + i));
        } else if (i == 7u) {
            const size_t long_len = full + 8u;
            assert(long_len <= sizeof buf);
            seal_tail(buf, long_len, m, i & 3u, 0u, ~0ull, done, 0u);
            push_dsp(rx, ops, buf, long_len, tick_of(90000u + i));
        }
        else push_dsp(rx, ops, buf, full, tick_of(90000u + i));
    }
}

static void scenario_tell_snr(void *rx, const walk_receiver_ops *ops) {
    uint64_t at = 800000u;
    const size_t chunk = 32000u;
    const unsigned need = (unsigned)(AVATAR_RATE_HZ / 4u / chunk) + 2u;
    for (unsigned k = 0; k < need; k++) {
        int16_t *iq = iq_exact(chunk, NULL, NULL);
        push_ok(rx, ops, (uint8_t)(k & 3u), at, iq, chunk);
        free(iq);
        at += chunk;
    }
}

static void scenario_dsp_ok_and_telem(void *rx, const walk_receiver_ops *ops) {
    static uint8_t buf[WALK_BLOCKS_MAX];
    uint64_t at = 1200000u;
    const size_t chunk = 32000u;
    const unsigned need = (unsigned)(AVATAR_RATE_HZ / 4u / chunk) + 2u;
    for (unsigned k = 0; k < need; k++) {
        int16_t *iq = iq_exact(chunk, NULL, NULL);
        push_ok(rx, ops, (uint8_t)(k & 1u), at, iq, chunk);
        free(iq);
        at += chunk;
    }
    const uint32_t pairs = walk_dsp_bytes(2u) / AVATAR_DSP_PAIR;
    const size_t len = seal_dsp(buf, sizeof buf, 2u, 0u, 0u, 3u, pair_mask(pairs), 0u);
    assert(len);
    push_dsp(rx, ops, buf, len, tick_of(at));
}

/* A burst's blocks: all four; with one missing; one twice; of another window; and a block that no burst has */
static void scenario_dsp_bursts(void) {
    static uint8_t buf[WALK_BLOCKS_MAX];
    static const struct { uint8_t seq, block; } sent[] = {
        { 1, 0 }, { 1, 1 }, { 1, 2 }, { 1, 3 }, { 2, 0 }, { 2, 2 }, { 3, 1 }, { 3, 1 }, { 4, 0 }, { 4, 1 }, { 4, 2 }, { 4, 3 },
    };
    const walk_sink sink = { .access_unit = on_au, .osd = on_osd, .telemetry = on_telem };
    const walk_receiver_ops *ops = walk_receiver_radio();
    void *rx = ops->open(&sink);
    assert(rx);
    const avatar_receiver_fuzz_hit before = *avatar_receiver_fuzz_hits();
    for (size_t i = 0; i < sizeof sent / sizeof *sent; i++) {
        const size_t len = seal_dsp(buf, sizeof buf, 1u, sent[i].block, 0u, ~0ull, 0xffu, 8u);
        assert(len);
        burst_of(buf, len, sent[i].seq, 5000u);
        const walk_dsp_result r = { .type = WALK_DSP_AVATAR, .data = buf, .len = len, .tick = tick_of(100000u + 160452u * sent[i].seq) };
        assert(ops->push_dsp(rx, &r) == 0);
    }
    const avatar_receiver_fuzz_hit *h = avatar_receiver_fuzz_hits();
    assert(h->dsp_burst - before.dsp_burst == 2u);
    assert(h->dsp_part - before.dsp_part == 3u); /* window 2's, and window 3's twice */
    const size_t len = seal_dsp(buf, sizeof buf, 1u, 0u, 0u, ~0ull, 0xffu, 8u);
    walk_rec *b = rec_at(buf, (uint32_t)(len - sizeof(walk_rec)));
    b->w[WALK_B_WHAT] |= AVATAR_BLOCKS;
    walk_rec_seal(b);
    const walk_dsp_result r = { .type = WALK_DSP_AVATAR, .data = buf, .len = len, .tick = 0 };
    assert(ops->push_dsp(rx, &r) < 0);
    assert(h->dsp_block - before.dsp_block == 1u);
    ops->close(rx);
}

/* Regression: 0x40000000 passes times 10 wrapped to INT_MIN as an int, and right words minus that overflowed. The receiver is a
 * new one, so that no pair counted before divides the passes down: every block here says that none is done. */
static void regression_dsp_passes_wrap(void) {
    static uint8_t buf[WALK_BLOCKS_MAX];
    const walk_sink sink = { .access_unit = on_au, .osd = on_osd, .telemetry = on_telem };
    const walk_receiver_ops *ops = walk_receiver_radio();
    void *rx = ops->open(&sink);
    assert(rx);
    const unsigned before = g_telem;
    g_quality = -1;
    for (unsigned i = 0; i < 1024u && g_telem == before; i++) {
        const size_t len = seal_dsp(buf, sizeof buf, 1u, i & 3u, 0u, ~0ull, 0u, i ? 0u : 0x40000000u);
        assert(len);
        push_dsp(rx, ops, buf, len, tick_of(1301000u + i));
    }
    assert(g_telem == before + 1u);
    assert(g_quality == 0); /* that much work for no pair: no bars */
    ops->close(rx);
}

static void scenario_flush_partial(void *rx, const walk_receiver_ops *ops) {
    uint64_t at = 200000u;
    sim_one_burst(rx, ops, &at, 2, 35.0, 1);
    if (ops->dsp_how) (void)ops->dsp_how(rx);
    ops->flush(rx);
}

static void scenario_force_work_fail(void *rx, const walk_receiver_ops *ops) {
    const size_t n = AVATAR_BURST + AVATAR_START + 8192u;
    int16_t *iq = iq_exact(n, NULL, NULL);
    for (size_t i = 0; i < n; i++) {
        const uint32_t p = (uint32_t)(i & 1023u);
        const int16_t v = (int16_t)(((int)((p * 73u) & 2047u)) - 1024);
        iq[2 * i] = v;
        iq[2 * i + 1] = (int16_t)(v / 2);
    }
    uint64_t at = 1500000u;
    for (size_t off = 0; off < n; ) {
        const size_t chunk = n - off < 4096u ? n - off : 4096u;
        push_ok(rx, ops, 0, at + off, iq + 2 * off, chunk);
        off += chunk;
    }
    free(iq);
    ops->flush(rx);
    assert(avatar_receiver_fuzz_hits()->work_fail > 0u);
}

static void fuzz_round(void *rx, const walk_receiver_ops *ops, unsigned r) {
    uint64_t at = (uint64_t)rnd(1u << 20) + (uint64_t)r * 131u;
    switch (rnd(16u)) {
    case 0: {
        const int ants = 1 + (int)rnd(4), partial = rnd(3) == 0;
        const double snr = 4.0 + (double)rnd(30);
        for (unsigned n = 1u + rnd(3u); n; n--) sim_one_burst(rx, ops, &at, ants, snr, partial); /* some in a row: pictures go over bursts */
        break;
    }
    case 1:
    case 2: {
        static uint8_t buf[WALK_BLOCKS_MAX];
        const uint32_t nyb = 1u + rnd(3u);
        const uint32_t pairs = walk_dsp_bytes(nyb) / AVATAR_DSP_PAIR;
        const uint32_t done_all = pair_mask(pairs);
        const uint32_t done = rnd(3u) == 0u ? 0u : (rnd(3u) == 1u ? done_all : rnd(done_all + 1u));
        const uint32_t passes_pick = rnd(6u);
        const uint32_t passes = passes_pick == 0u ? 0u :
                                passes_pick == 1u ? 1u :
                                passes_pick == 2u ? 16u :
                                passes_pick == 3u ? 0x40000000u :
                                passes_pick == 4u ? 0xffffffffu : rnd32();
        const uint64_t good = (uint64_t)rnd32() | ((uint64_t)rnd32() << 32);
        const uint32_t flags = rnd(16u);
        size_t len = seal_dsp(buf, sizeof buf, nyb, rnd(4u), flags, good, done, passes);
        assert(len);
        /* few windows, so that blocks of one meet; the start signal anywhere */
        burst_of(buf, len, rnd(3u), rnd(2u) ? rnd(200000u) : rnd32());
        walk_rec *b = rec_at(buf, (uint32_t)(len - sizeof(walk_rec)));
        switch (rnd(12u)) {
        case 0: buf[len - 1u - rnd(sizeof(walk_rec))] ^= (uint8_t)(1u << rnd(8u)); break;
        case 1: b->w[WALK_B_WHAT] = rnd32(), walk_rec_seal(b); break;
        case 2: len = rnd((uint32_t)len); break;
        case 3: b->w[WALK_B_WHAT] += AVATAR_BLOCKS, walk_rec_seal(b); break;
        default: break;
        }
        uint8_t *own = malloc(len + !len); /* no byte more than said */
        assert(own);
        memcpy(own, buf, len);
        push_dsp(rx, ops, own, len, tick_of(at));
        free(own);
        break;
    }
    default: {
        const size_t n = 1u + rnd(12000u);
        int16_t *iq = iq_exact(n, NULL, NULL);
        (void)push_chunk(rx, ops, (uint8_t)rnd(4u), at, iq, n);
        free(iq);
        if (rnd(5) == 0) ops->flush(rx);
        break;
    }
    }
}

static void assert_hits(void) {
    const avatar_receiver_fuzz_hit *h = avatar_receiver_fuzz_hits();
    assert(h);
#define NEED(F) assert(h->F > 0u)
    NEED(iq_bad);
    NEED(gap_restart);
    NEED(iq_late_whole);
    NEED(iq_late_part);
    NEED(iq_room);
    NEED(iq_gap_zero);
    NEED(work_no_find);
    NEED(work_wait);
    NEED(work_fail);
    NEED(work_ok);
    NEED(drop_quiet);
    NEED(tell_snr);
    NEED(tell_dsp);
    NEED(dsp_type);
    NEED(dsp_short);
    NEED(dsp_magic);
    NEED(dsp_bytes);
    NEED(dsp_len);
    NEED(dsp_block);
    NEED(dsp_ok);
    NEED(dsp_burst);
    NEED(dsp_part);
    NEED(flush_path);
    NEED(dsp_how);
#undef NEED
    assert(g_telem > 0u && g_units > 0u && g_keys > 0u);
    printf("avatar_receiver_fuzz: hits iq %u gap %u late %u/%u room %u zero %u find %u wait %u fail %u ok %u "
           "drop %u tel_snr %u tel_dsp %u dsp_* %u/%u/%u/%u/%u ok %u flush %u how %u telem %u units %u keys %u\n",
           h->iq_bad, h->gap_restart, h->iq_late_whole, h->iq_late_part, h->iq_room, h->iq_gap_zero, h->work_no_find,
           h->work_wait, h->work_fail, h->work_ok, h->drop_quiet, h->tell_snr, h->tell_dsp, h->dsp_type,
           h->dsp_short, h->dsp_magic, h->dsp_bytes, h->dsp_len, h->dsp_ok, h->flush_path, h->dsp_how, g_telem, g_units, g_keys);
}

static void run_seed(uint32_t seed, unsigned rounds) {
    g_rng = seed;
    g_telem = g_units = g_keys = 0;
    g_video_at = 0;
    avatar_receiver_fuzz_hit_reset();
    const walk_sink sink = { .access_unit = on_au, .osd = on_osd, .telemetry = on_telem };
    const walk_receiver_ops *ops = walk_receiver_radio();
    void *rx = ops->open(&sink);
    assert(rx);
    scenario_rejects(rx, ops);
    scenario_late_and_zero(rx, ops);
    scenario_late_whole_skip(rx, ops);
    scenario_dsp_malformed(rx, ops);
    uint64_t sim_at = 300000u;
    for (unsigned i = 0; i < 4u; i++) {
        sim_one_burst(rx, ops, &sim_at, 2, 40.0, 0);
        if (ops->dsp_how) (void)ops->dsp_how(rx);
    }
    for (unsigned i = 0; i < 6u; i++) sim_one_burst(rx, ops, &sim_at, 1, 2.5, 0);
    scenario_tell_snr(rx, ops);
    scenario_dsp_ok_and_telem(rx, ops);
    scenario_flush_partial(rx, ops);
    scenario_force_work_fail(rx, ops);
    scenario_gap_and_room(rx, ops);
    scenario_dsp_bursts();
    /* The random rounds have to come to the deep paths by themselves: what the scenarios did is not counted */
    const avatar_receiver_fuzz_hit was = *avatar_receiver_fuzz_hits(), *now = avatar_receiver_fuzz_hits();
    const unsigned units = g_units, keys = g_keys, telem = g_telem;
    for (unsigned r = 0; r < rounds; r++) fuzz_round(rx, ops, r);
    ops->flush(rx);
    ops->close(rx);
#define AGAIN(F) assert(now->F > was.F && "the random rounds never reached " #F)
    AGAIN(gap_restart);
    AGAIN(iq_late_whole);
    AGAIN(iq_late_part);
    AGAIN(iq_room);
    AGAIN(iq_gap_zero);
    AGAIN(work_wait);
    AGAIN(work_ok);
    AGAIN(drop_quiet);
    AGAIN(tell_dsp);
    AGAIN(dsp_magic);
    AGAIN(dsp_len);
    AGAIN(dsp_block);
    AGAIN(dsp_ok);
    AGAIN(dsp_part);
    AGAIN(flush_path);
#undef AGAIN
    assert(g_units > units && g_keys > keys && g_telem > telem);
    assert_hits();
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const unsigned rounds = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 0) : ROUNDS_DEFAULT;
    g_rng = 1u;
    video_load();
    regression_dsp_passes_wrap();
    static const uint32_t seeds[SEEDS] = { 0x9e3779b9u, 0xc0ffee00u, 0x243f6a88u };
    for (int s = 0; s < SEEDS; s++) run_seed(seeds[s], rounds);
    free(g_video);
    printf("avatar_receiver_fuzz: ok (%u rounds x %d seeds)\n", rounds, SEEDS);
    return 0;
}