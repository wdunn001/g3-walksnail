/*
 * walk_stream_test.c — the AP firmware's windows (dsp/m7/ap_stream.h) in walk_radio_sim.h: every sample that is called good is the
 * one its number says, in every format, over the timer's wrap; slow USB, late plans, a host that dies. The radio finds which sample
 * is where by looks at two registers, so all numbers of a stream may be off by the same few samples.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_radio_sim.h"

#include "walk_link.h"

/* Every sample tells its number: 4 antennas, or 2 of 16 bits */
static uint8_t byte_of(uint64_t sample, unsigned k) {
    uint64_t z = (sample % WALK_STREAM_WRAP * 8u + k) * 0x9e3779b97f4a7c15ull;
    z = (z ^ z >> 29) * 0xbf58476d1ce4e5b9ull;
    return (uint8_t)(z >> 40);
}
static void air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
    for (uint32_t i = 0; i < n; i++) for (unsigned k = 0; k < 8u; k++) out[i][k] = byte_of(sample + i, k);
}

static walk_parser g_p;
static walk_window g_w;
static struct { uint32_t windows, bad, answers, status, first_at, last_at, last_plan, good, sent; int have; int32_t off; uint32_t least, most; } g;
static walk_plan g_next;       /* sent when g_when windows are there */
static uint32_t g_when, g_stop_when, g_stuck_when;

static void order(uint32_t op, const walk_plan *p) {
    uint32_t m[4 + sizeof *p / 4u] = { FPVS_MAGIC, FPVS_CMD_STREAM, op, p ? (uint32_t)sizeof *p : 0u };
    if (p) memcpy(m + 4, p, sizeof *p);
    sim_send_out(m, 16u + (p ? (uint32_t)sizeof *p : 0u));
}

static void host(const uint8_t *data, size_t n) {
    const int ended = g_p.ended;
    g_p.ended = 0;
    if (walk_parse(&g_p, &g_w, data, n)) {
        const uint32_t format = g_w.head.w[WALK_H_FORMAT] & 0xffu, pick = g_w.head.w[WALK_H_FORMAT] >> 8, bytes = walk_sample_bytes(format), at = g_w.head.w[WALK_H_AT];
        const unsigned from = format == WALK_F_QUAD8 ? 0u : format == WALK_F_ONE8 ? 2u * pick : 4u * pick;
        for (int32_t o = -16; !g.have && g_w.chunks && o <= 16; o++) {
            unsigned same = 0;
            for (uint32_t i = 0; i < 64u; i++) same += g_w.data[i * bytes] == byte_of((uint64_t)((int64_t)at + WALK_STREAM_WRAP + o + i), from);
            if (same == 64u) g.have = 1, g.off = o;
        }
        for (uint32_t i = 0; i < g_w.chunks * WALK_CHUNK; i++)
            for (unsigned k = 0; k < bytes; k++) g.bad += g_w.data[i * bytes + k] != byte_of((uint64_t)((int64_t)at + WALK_STREAM_WRAP + g.off + i), from + k);
        assert(g_w.head.w[WALK_H_KHZ] == 5805000u);
        if (g.windows) {
            const uint32_t d = walk_add(at, WALK_STREAM_WRAP - g.last_at);
            if (d < g.least) g.least = d;
            if (d > g.most) g.most = d;
        } else g.first_at = at, g.least = ~0u;
        g.last_at = at;
        g.last_plan = g_w.head.w[WALK_H_PLAN];
        g.good += g_w.chunks;
        g.sent += g_w.tail.w[WALK_T_SENT];
        g.windows++;
        if (g_when && g.windows == g_when) order(WALK_OP_PLAN, &g_next);
        if (g_stop_when && g.windows == g_stop_when) order(WALK_OP_STOP, NULL);
        if (g_stuck_when && g.windows == g_stuck_when) g_sim.stuck = 1;
    }
    if (g_p.ended) g.answers++, g.status = g_p.status;
    g_p.ended |= ended;
}

static void fresh(uint64_t now, uint32_t place) {
    sim_init(now, place, air, host);
    memset(&g_p, 0, sizeof g_p);
    memset(&g, 0, sizeof g);
    g_when = g_stop_when = g_stuck_when = 0u;
}

static void new_host(void) {
    const walk_plan p = { .id = 9u, .at = WALK_AT_NOW, .period = 160452u, .chunks = 31u };
    memset(&g_p, 0, sizeof g_p);
    memset(&g, 0, sizeof g);
    g_stuck_when = 0u;
    g_sim.stuck = 0;
    g_sim.fill = 0;
    order(WALK_OP_START, &p);
}

static uint32_t g_tune_status;
static void tune_host(const uint8_t *data, size_t n) {
    uint32_t w[4];
    if (n < 16u) return;
    memcpy(w, data, sizeof w);
    if (w[0] == FPVS_MAGIC) g_tune_status = w[2];
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    g_w.room = WALK_WINDOW_BYTES;
    g_w.data = malloc(g_w.room);
    const uint32_t MS = 22400u;
    const walk_plan burst = { .id = 7u, .at = WALK_AT_NOW, .period = 160452u, .period_256 = 111u, .chunks = 31u };

    /* the timer as numbers of samples: 192 ticks are 35 */
    assert(walk_timer_sample(0u) == 0u && walk_timer_sample(1u << 20) == MS && walk_timer_sample(1023u << 20 | 122879u) == WALK_STREAM_WRAP - 1u);
    for (uint32_t t = 0; t < 122880u; t++) assert(walk_timer_sample(t) == t * 35u / 192u);
    assert(walk_diff(5u, WALK_STREAM_WRAP - 5u) == 10 && walk_diff(WALK_STREAM_WRAP - 5u, 5u) == -10);

    /* every format, over the timer's wrap */
    static const struct { uint32_t format, picks; } f[] = { { WALK_F_QUAD8, 1 }, { WALK_F_ONE16, 2 }, { WALK_F_PAIR8, 2 }, { WALK_F_ONE8, 4 } };
    for (unsigned i = 0; i < 4u; i++) {
        for (uint32_t pick = 0; pick < f[i].picks; pick++) {
            fresh(5ull * WALK_STREAM_WRAP - 60u * MS, 12345u + 7001u * pick + i);
            if (f[i].format == WALK_F_ONE16) ((volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL)->ant_mask = 3u;
            walk_plan p = burst;
            p.format = f[i].format, p.pick = pick, p.count = 20u;
            order(WALK_OP_START, &p);
            sim_run(200u * MS);
            const walk_rec t = g_w.tail;
            printf("format %u pick %u: %u windows, %u..%u samples apart, bad %u, all off by %d, behind %u, lag %u\n", p.format, pick, g.windows, g.least, g.most, g.bad, g.off, t.w[WALK_T_BEHIND], t.w[WALK_T_LAG]);
            assert(g.have && g.windows == 20u && g.answers == 2u && !g.status && !g.bad && !g_p.lost && !g_p.broken && !g_p.cut);
            assert(g.last_at < g.first_at && g_p.turns == 1u); /* the wrap was in between */
            assert(g.least >= 160452u - 128u && g.most <= 160453u + 128u);
            const uint32_t all = walk_add(g.last_at, WALK_STREAM_WRAP - g.first_at), want = (uint32_t)(19ull * (160452u * 256u + 111u) / 256u);
            assert(all + 129u > want && all < want + 129u);
        }
    }

    /* without a gap: every sample there is */
    fresh(1000u * MS, 0u);
    walk_plan p = { .id = 1u, .format = WALK_F_ONE8, .pick = 1u, .at = WALK_AT_NOW, .period = 32u * WALK_CHUNK, .chunks = 32u };
    order(WALK_OP_START, &p);
    sim_run(400u * MS);
    printf("continuous: %u windows, %u..%u apart, bad %u, skipped %u\n", g.windows, g.least, g.most, g.bad, g_w.head.w[WALK_H_SKIPPED]);
    assert(g.windows > 60u && g.least == p.period && g.most == p.period && !g.bad && !g_p.cut && !g_w.head.w[WALK_H_SKIPPED]);

    /* another plan on the way, then STOP: one answer more, and the radio takes commands again */
    fresh(3u * MS, 777u);
    p = burst;
    p.format = WALK_F_PAIR8;
    g_next = p;
    g_next.id = 8u, g_next.at = 40000u, g_next.pick = 1u;
    g_when = 5u, g_stop_when = 12u;
    order(WALK_OP_START, &p);
    sim_run(150u * MS);
    assert(g.windows >= 12u && g.windows <= 13u && g.last_plan == 8u && g.answers == 2u && !g.bad && !g_st.have_plan);
    const uint64_t off = ((uint64_t)walk_add(g.last_at, WALK_STREAM_WRAP - 40000u) * 256u + 40000u) % (160452u * 256u + 111u);
    assert(off < 80000u); /* it lies on the new plan's grid */
    order(WALK_OP_STOP, NULL);
    g_sim.end = UINT64_MAX;
    sim_run(5u * MS);
    assert(g.answers == 3u && !g.status);

    /* a plan of another kind of ring is not taken; a wrong start is refused, and nothing comes */
    static const struct { uint32_t chunks, format, len, want; } no[] = { { 0u, 0u, 32u, 0xe0000006u }, { 33u, 0u, 32u, 0xe0000006u }, { 31u, 9u, 32u, 0xe0000006u },
        { 31u, WALK_F_ONE16, 32u, 0xe0000007u }, { 31u, 0u, 28u, 0xe0000005u } };
    for (unsigned i = 0; i < sizeof no / sizeof no[0]; i++) {
        fresh(MS, 0u);
        uint32_t m[12] = { FPVS_MAGIC, FPVS_CMD_STREAM, WALK_OP_START, no[i].len };
        p = burst;
        p.chunks = no[i].chunks, p.format = no[i].format;
        memcpy(m + 4, &p, sizeof p);
        sim_send_out(m, 16u + no[i].len);
        sim_run(30u * MS);
        assert(g.answers == 1u && g.status == no[i].want && !g.windows);
    }

    /* the slower USB is, the fewer chunks are good; what is called good is good */
    uint32_t before = ~0u;
    for (uint32_t mb = 160u; mb >= 40u; mb -= 40u) {
        fresh(50u * MS, 4321u);
        g_sim.usb_bytes = 256u * mb * 10u / 224u;
        p = burst;
        order(WALK_OP_START, &p);
        sim_run(400u * MS);
        printf("four antennas, USB %u MB/s: %u windows, %u of %u chunks good, bad %u, skipped %u\n", mb, g.windows, g.good, g.sent, g.bad, g_w.head.w[WALK_H_SKIPPED]);
        assert(!g.bad && g.windows && g.good <= before);
        if (mb == 160u) assert(g.good == g.windows * 31u);
        if (mb == 40u) assert(g.good < g.windows * 31u && g_p.cut);
        before = g.good;
    }

    /* copying takes longer than the samples: the same */
    fresh(50u * MS, 4321u);
    g_sim.copy = 8000u;
    p = burst;
    p.format = WALK_F_PAIR8;
    order(WALK_OP_START, &p);
    sim_run(400u * MS);
    printf("slow copy: %u windows, %u of %u chunks good, bad %u\n", g.windows, g.good, g.sent, g.bad);
    assert(!g.bad && g.windows && g.good < g.sent);

    /* the host dies while windows come: the radio gives up after 200 ms and answers the next one */
    fresh(50u * MS, 4321u);
    order(WALK_OP_START, &burst);
    g_stuck_when = 9u;
    g_sim.wake_at = g_sim.now + 500u * MS;
    g_sim.wake = new_host;
    sim_run(900u * MS);
    printf("host died: %u windows before, %u after, bad %u\n", 9u, g.windows, g.bad);
    assert(g.windows > 40u && g.answers == 1u && !g.status && !g.bad);

    /* tuning by nf and by kHz, with and without a gain; no other command does anything */
    static const struct { uint32_t cmd, a0, a1, want; } k[] = { { FPVS_CMD_TUNE_5G, 5839000u, 5u | WALK_TUNE_QUAD, 0u }, { FPVS_CMD_TUNE_5G, 5839u - 3186u, 5u | WALK_TUNE_QUAD | WALK_TUNE_GAIN(-10), 0u },
        { FPVS_CMD_TUNE_5G, 6100000u, 5u, 0xe0000003u }, { 11u, 0u, 0u, 0xdead0001u } };
    for (unsigned i = 0; i < 4u; i++) {
        fresh(MS, 0u);
        const uint32_t m[4] = { FPVS_MAGIC, k[i].cmd, k[i].a0, k[i].a1 };
        sim_send_out(m, sizeof m);
        g_sim.host = tune_host;
        sim_run(30u * MS);
        assert(g_tune_status == k[i].want);
        if (!k[i].want) assert(g_sim.tuned[0] == k[i].a0 && g_sim.tuned[1] == 0x20fu && (int32_t)g_sim.tuned[2] == (i ? -10 : FPVOS_L1C_GAIN_DB_MAX));
    }
    free(g_w.data);
    printf("walk_stream_test: OK\n");
    return 0;
}
