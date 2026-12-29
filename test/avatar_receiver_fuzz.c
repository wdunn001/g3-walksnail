/*
 * avatar_receiver_fuzz.c — deterministic ASan/UBSan fuzz of walk_receiver_radio() (service/avatar_receiver.c) and the receive path it drives.
 *
 * Structured rounds mix valid sim bursts, hostile IQ timing, and corrupt DSP blocks. Counters in avatar_receiver.c must all be non-zero.
 *
 * avatar_receiver_fuzz [ROUNDS]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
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

enum { IQ_PAD = 3u * 119296u + 512u };

static uint32_t g_rng;
static unsigned g_telem;

static uint32_t rnd(uint32_t n) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return n ? g_rng % n : 0u;
}

static uint32_t tick_of(uint64_t sample) { return (uint32_t)(sample * 192u / 35u); }

static void on_telem(void *c, const walk_telemetry *t) {
    (void)c;
    (void)t;
    g_telem++;
}

static void on_au(void *c, const uint8_t *p, size_t n, int k) {
    (void)c;
    (void)p;
    (void)n;
    (void)k;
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

static size_t seal_dsp(uint8_t *buf, size_t cap, uint32_t dsp_nyb, unsigned block, uint32_t flags, uint64_t good) {
    const uint32_t body = walk_dsp_bytes(dsp_nyb);
    if (!body || body + sizeof(walk_rec) > cap) return 0;
    memset(buf, (int)rnd(256), body);
    walk_rec *r = rec_at(buf, body);
    memset(r, 0, sizeof *r);
    r->w[WALK_B_MAGIC] = WALK_BLOCK_MAGIC;
    r->w[WALK_B_WHAT] = (block & 3u) | (dsp_nyb << 8) | (flags << 16);
    r->w[WALK_B_GOOD] = (uint32_t)good;
    r->w[WALK_B_GOOD_2] = (uint32_t)(good >> 32);
    r->w[WALK_B_DONE] = (uint32_t)((1u << (body / AVATAR_DSP_PAIR)) - 1u);
    walk_rec_seal(r);
    return body + sizeof(walk_rec);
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

/* Regression: skip entire chunk when overlap exceeds the packet (late iq_late_skip return 0). */
static void regression_late_whole_skip(void *rx, const walk_receiver_ops *ops) {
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
        const size_t full = seal_dsp(buf, sizeof buf, m, i & 3u, 0, ~0ull);
        assert(full);
        if (i == 3u) buf[full - 4u] ^= 0xffu;
        if (i == 4u) buf[0] ^= 1u;
        if (i == 5u) push_dsp(rx, ops, buf, full - 10u, tick_of(90000u + i));
        else if (i == 6u) {
            walk_rec *r = rec_at(buf, walk_dsp_bytes(m));
            r->w[WALK_B_WHAT] = (r->w[WALK_B_WHAT] & 0xffff00ffu);
            walk_rec_seal(r);
            push_dsp(rx, ops, buf, full, tick_of(90000u + i));
        } else if (i == 7u) push_dsp(rx, ops, buf, full + 8u, tick_of(90000u + i));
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
    const size_t len = seal_dsp(buf, sizeof buf, 2u, 0, 0, 3u);
    assert(len);
    push_dsp(rx, ops, buf, len, tick_of(at));
}

static void scenario_flush_partial(void *rx, const walk_receiver_ops *ops) {
    uint64_t at = 200000u;
    sim_one_burst(rx, ops, &at, 2, 35.0, 1);
    if (ops->dsp_how) (void)ops->dsp_how(rx);
    ops->flush(rx);
}

static void fuzz_round(void *rx, const walk_receiver_ops *ops, unsigned r) {
    uint64_t at = (uint64_t)rnd(1u << 20) + (uint64_t)r * 131u;
    switch (rnd(16u)) {
    case 0:
        sim_one_burst(rx, ops, &at, 1 + (int)rnd(4), 4.0 + (double)rnd(30), rnd(3) == 0);
        break;
    case 1:
    case 2: {
        static uint8_t buf[WALK_BLOCKS_MAX];
        const size_t n = 1u + rnd((uint32_t)(sizeof buf - sizeof(walk_rec)));
        uint8_t *p = malloc(n);
        assert(p);
        for (size_t i = 0; i < n; i++) p[i] = (uint8_t)rnd(256);
        if (n >= sizeof(walk_rec)) {
            const uint32_t tail = (uint32_t)((n - sizeof(walk_rec)) & ~(sizeof(uint32_t) - 1u));
            if (tail + sizeof(walk_rec) <= n) {
                walk_rec *rec = rec_at(p, tail);
                rec->w[WALK_B_MAGIC] = WALK_BLOCK_MAGIC;
                walk_rec_seal(rec);
            }
        }
        push_dsp(rx, ops, p, n, tick_of(at));
        free(p);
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
    NEED(iq_late_skip);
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
    NEED(dsp_ok);
    NEED(flush_path);
    NEED(dsp_how);
#undef NEED
    assert(g_telem > 0u);
    printf("avatar_receiver_fuzz: hits iq %u gap %u late %u room %u zero %u find %u wait %u fail %u ok %u "
           "drop %u tel_snr %u tel_dsp %u dsp_* %u/%u/%u/%u/%u ok %u flush %u how %u telem %u\n",
           h->iq_bad, h->gap_restart, h->iq_late_skip, h->iq_room, h->iq_gap_zero, h->work_no_find, h->work_wait,
           h->work_fail, h->work_ok, h->drop_quiet, h->tell_snr, h->tell_dsp, h->dsp_type, h->dsp_short, h->dsp_magic,
           h->dsp_bytes, h->dsp_len, h->dsp_ok, h->flush_path, h->dsp_how, g_telem);
}

static void run_seed(uint32_t seed, unsigned rounds) {
    g_rng = seed;
    g_telem = 0;
    avatar_receiver_fuzz_hit_reset();
    const walk_sink sink = { .access_unit = on_au, .osd = on_osd, .telemetry = on_telem };
    const walk_receiver_ops *ops = walk_receiver_radio();
    void *rx = ops->open(&sink);
    assert(rx);
    scenario_rejects(rx, ops);
    scenario_late_and_zero(rx, ops);
    regression_late_whole_skip(rx, ops);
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
    scenario_gap_and_room(rx, ops);
    for (unsigned r = 0; r < rounds; r++) fuzz_round(rx, ops, r);
    ops->flush(rx);
    ops->close(rx);
    assert_hits();
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const unsigned rounds = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 0) : ROUNDS_DEFAULT;
    static const uint32_t seeds[SEEDS] = { 0x9e3779b9u, 0xc0ffee00u, 0x243f6a88u };
    for (int s = 0; s < SEEDS; s++) run_seed(seeds[s], rounds);
    printf("avatar_receiver_fuzz: ok (%u rounds x %d seeds)\n", rounds, SEEDS);
    return 0;
}