/*
 * walk_dsp_test.c: the AP firmware with a DSP (avatar_dsp_model.h) that is not there, damaged, dead, too slow, or interrupted: samples keep coming, no window is left out,
 * and no word is called right that is not. Then the host's side: samples until the signal is known, the DSP after that, and back.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_radio_sim.h"

#include "avatar_dsp_model.h"
#include "avatar_sim.h"
#include "walk_link.h"

enum { PERIOD = 160452, FIRST = 30000 /* the start signal's place in a period */ };

typedef struct { avatar_mod mod; uint8_t (*air)[8]; sim_burst b; } signal_t;
static signal_t g_sig[2];
static uint64_t g_begin, g_change; /* from that sample on the second one */
static void make_off(signal_t *s, avatar_mod m, int ports, double snr, double carrier, double ppm, uint64_t seed) {
    static cpx *out[2];
    static avatar_ci16 *x[4];
    for (int q = 0; q < 2 && !out[q]; q++) out[q] = calloc(AVATAR_BURST, sizeof **out);
    for (int a = 0; a < 4 && !x[a]; a++) x[a] = calloc(PERIOD, sizeof **x);
    sim_rng rng = { seed, 0, 0 };
    s->mod = s->b.mod = m, s->b.ports = ports;
    sim_random(&s->b, &rng);
    sim_send(&s->b, &rng, out);
    sim_path way;
    sim_path_plain(&way, snr);
    way.at = FIRST, way.carrier_hz = carrier, way.ppm = ppm;
    sim_receive(&way, ports, out, &rng, 4, x, PERIOD);
    free(s->air);
    s->air = malloc(PERIOD * sizeof *s->air);
    for (int i = 0; i < PERIOD; i++) for (int a = 0; a < 4; a++) s->air[i][2 * a] = (uint8_t)(int8_t)(x[a][i].i >> 4), s->air[i][2 * a + 1] = (uint8_t)(int8_t)(x[a][i].q >> 4);
}
static void make(signal_t *s, avatar_mod m, double snr, uint64_t seed) { make_off(s, m, 1, snr, 1500, 0, seed); }
static const signal_t *at_time(uint64_t s) { return &g_sig[g_change && s >= g_change]; }
static void air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
    for (uint32_t i = 0; i < n; i++) memcpy(out[i], at_time(sample + i)->air[(sample + i - g_begin) % PERIOD], 8);
}

static walk_parser g_p;
static walk_window g_w;
static struct { uint32_t windows, blocks, right, wrong, words, flags, is, skipped, answers, only; int behind; } g;
static uint32_t g_stop_when, g_dsp_from; /* that window on, the link uses the DSP */
static void order(uint32_t op, const walk_plan *p) {
    uint32_t m[4 + sizeof *p / 4u] = { FPVS_MAGIC, FPVS_CMD_STREAM, op, p ? (uint32_t)sizeof *p : 0u };
    if (p) memcpy(m + 4, p, sizeof *p);
    sim_send_out(m, 16u + (p ? (uint32_t)sizeof *p : 0u));
}
static void count(void) {
    static uint8_t data[AVATAR_BLOCK_BYTES_MAX];
    size_t at = 0;
    walk_rec r;
    g.windows++;
    g.is = g_w.tail.w[WALK_T_DSP] >> 16;
    g.skipped = g_w.head.w[WALK_H_SKIPPED];
    for (const uint8_t *p; (p = walk_block_next(&g_w, &at, &r)) != NULL;) {
        const uint32_t dsp = r.w[WALK_B_WHAT] >> 8 & 0xffu;
        const int pairs = (int)walk_dsp_bytes(dsp) / 384;
        const sim_burst *b = (int)g_sig[0].mod == AVATAR_QPSK + (int)(dsp & 3u) - 1 ? &g_sig[0].b : &g_sig[1].b;
        const uint64_t good = avatar_dsp_block(p, pairs, r.w[WALK_B_GOOD] | (uint64_t)r.w[WALK_B_GOOD_2] << 32, data);
        assert(r.w[WALK_B_SEQ] == g_w.head.w[WALK_H_SEQ]);
        for (int w = 0; w < 2 * pairs; w++) if (good >> w & 1u) {
            const int same = !memcmp(data + 144 * w, b->data[r.w[WALK_B_WHAT] & 3u] + 144 * w, 144);
            g.right += (uint32_t)same, g.wrong += (uint32_t)!same;
        }
        g.words += (uint32_t)(2 * pairs), g.blocks++, g.flags |= r.w[WALK_B_WHAT] >> 16;
        if ((int)r.w[WALK_B_BEHIND] > g.behind) g.behind = (int)r.w[WALK_B_BEHIND];
    }
    assert(at == g_w.blocks);
}
static walk_link *g_link;
static char g_log[200];
static void host(const uint8_t *data, size_t n) {
    const int ended = g_p.ended;
    g_p.ended = 0;
    if (walk_parse(&g_p, &g_w, data, n)) {
        count();
        g_log[(g.windows - 1u) % 199u] = (char)('0' + (g_w.head.w[WALK_H_FORMAT] >> 16 & 3u));
        g.only += (g_w.head.w[WALK_H_FORMAT] >> 16 & WALK_DSP_ONLY) != 0u;
        if (g_dsp_from && g.windows == g_dsp_from) g_link->use_dsp = 1;
        if (g_link && walk_link_window(g_link, &g_w)) order(WALK_OP_PLAN, &g_link->track.plan);
        if (g_stop_when && g.windows == g_stop_when) order(WALK_OP_STOP, NULL);
    }
    g.answers += (uint32_t)g_p.ended;
    g_p.ended |= ended;
}

static void fresh(void) {
    const uint64_t now = 7ull * WALK_STREAM_WRAP - 12u * PERIOD; /* the timer wraps on the way */
    g_begin = now, g_change = 0;
    sim_init(now, 1234u, air, host);
    model_init();
    memset(&g_p, 0, sizeof g_p);
    memset(&g, 0, sizeof g);
    g.behind = INT32_MIN;
    g_stop_when = 0u;
    g_link = NULL;
    memset(g_log, 0, sizeof g_log);
    memset((void *)(uintptr_t)AVATAR_STAGE_AT, 0, 64);
}
static void say(const char *what) {
    printf("%-30s %3u windows, %3u blocks, %5u of %5u words right, %u wrong, flags %x, DSP %u, last block %d after the burst, cut %u, skipped %u\n", what, g.windows, g.blocks, g.right, g.words, g.wrong,
           g.flags, g.is, g.behind, g_p.cut, g.skipped);
    assert(!g.wrong && !g_p.lost && !g_p.broken && !g_p.cut);
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    g_w.room = WALK_WINDOW_BYTES;
    g_w.data = malloc(g_w.room);
    make(&g_sig[0], AVATAR_QAM64, 27, 3);
    make(&g_sig[1], AVATAR_QPSK, 27, 4);
    const uint32_t both = 3u | WALK_DSP_ANT(2u), start = (uint32_t)((7ull * WALK_STREAM_WRAP - 12u * PERIOD + FIRST - WALK_BEFORE_START) % WALK_STREAM_WRAP);
    const walk_plan plan = { .id = 1u, .format = WALK_F_ONE8, .pick = 2u | both << 8, .at = start, .period = PERIOD, .chunks = 31u };

    /* no address, no other antenna than there is, no third kind of layout */
    static const uint32_t no[][2] = { { WALK_F_ONE8, WALK_DSP_ONLY }, { WALK_F_ONE8, WALK_DSP_TWO }, { WALK_F_ONE8, 1u | WALK_DSP_OFF(1u) }, { WALK_F_ONE8, 1u | WALK_DSP_TWO | WALK_DSP_OFF(3u) },
        { WALK_F_ONE16, 1u | WALK_DSP_ANT(2u) }, { WALK_F_ONE8, 0x101u } };
    for (unsigned i = 0; i < sizeof no / sizeof no[0]; i++) {
        walk_plan p = plan;
        p.format = no[i][0], p.pick = no[i][1] << 8;
        assert(!walk_plan_ok(&p));
    }
    walk_plan often = plan;
    often.period = 31u * WALK_CHUNK;
    assert(walk_plan_ok(&plan) && !walk_plan_ok(&often));

    fresh();
    order(WALK_OP_START, &plan);
    sim_run(20u * PERIOD);
    say("nothing was loaded");
    assert(g.is == WALK_DSP_IS_ABSENT && !g.blocks && !g_dsp.boots && g.windows >= 17u);

    fresh();
    model_stage(1);
    order(WALK_OP_START, &plan);
    sim_run(20u * PERIOD);
    say("a bit of the image is wrong");
    assert(g.is == WALK_DSP_IS_ABSENT && !g.blocks && !g_dsp.boots);

    fresh();
    model_stage(0);
    g_dsp.never_boots = 1;
    order(WALK_OP_START, &plan);
    sim_run(20u * PERIOD);
    say("it does not start");
    assert(g.is == WALK_DSP_IS_DEAD && !g.blocks && g_dsp.boots == 3u && g.windows >= 14u);

    fresh();
    model_stage(0);
    order(WALK_OP_START, &plan);
    sim_run(20u * PERIOD);
    say("as it should be");
    const uint32_t usual = g.windows;
    assert(g.is == WALK_DSP_IS_ON && g.blocks == 4u * g.windows && g.right == g.words && !g.flags && !g.skipped && g_dsp.boots == 1u);

    fresh();
    model_stage(0);
    g_dsp.die_at = g_sim.now + 5u * PERIOD + 90000u; /* within a burst */
    order(WALK_OP_START, &plan);
    sim_run(20u * PERIOD);
    say("it dies in a burst");
    assert(g.is == WALK_DSP_IS_DEAD && (g.flags & WALK_B_DEAD) && g.windows + 1u >= usual && g_dsp.boots == 1u && g.right);
    assert(g_dsp.jobs[AD_OP_ROW] <= g.blocks / 4u * 50u); /* and is asked no more */

    /* the slower it is, the fewer words; the samples and the windows do not suffer */
    uint32_t before = ~0u;
    for (int slow = 15; slow <= 60; slow += 15) {
        char name[40];
        fresh();
        model_stage(0);
        g_dsp.slow = slow / 10.0;
        order(WALK_OP_START, &plan);
        sim_run(20u * PERIOD);
        snprintf(name, sizeof name, "%.1f times slower", slow / 10.0);
        say(name);
        assert(g.is == WALK_DSP_IS_ON && g.windows + 1u >= usual && !g.skipped && g.blocks == 4u * g.windows && g.right <= before);
        if (slow >= 30) assert(g.flags & (WALK_B_DROPPED | WALK_B_LATE));
        before = g.right;
    }

    /* a clock 40 ppm off, 64QAM from two ports: what one burst tells of the clock is good for the next, or the first block of each has no use of it */
    make_off(&g_sig[0], AVATAR_QAM64, 2, 28, 1500, 40, 3);
    fresh();
    model_stage(0);
    walk_plan two = plan;
    two.pick = 2u | (both | WALK_DSP_TWO) << 8;
    order(WALK_OP_START, &two);
    sim_run(20u * PERIOD);
    say("two ports, clock 40 ppm off");
    assert(g.is == WALK_DSP_IS_ON && g.windows + 1u >= usual && g.right >= g.words * 95u / 100u);

    /* a carrier further off than the start signal's three responses reach: the C receiver finds it to 76 kHz */
    for (int k = -70; k <= 70; k += 35) {
        char name[40];
        make_off(&g_sig[0], AVATAR_QAM64, 1, 27, 1e3 * k, 0, 3);
        fresh();
        model_stage(0);
        order(WALK_OP_START, &plan);
        sim_run(20u * PERIOD);
        snprintf(name, sizeof name, "carrier %d kHz off", k);
        say(name);
        assert(g.is == WALK_DSP_IS_ON && g.right == g.windows * 192u); /* the first burst too: it may begin a key picture */
    }
    make(&g_sig[0], AVATAR_QAM64, 27, 3);

    /* STOP while a job runs, and START again: what the old job leaves is nobody's */
    fresh();
    model_stage(0);
    g_stop_when = 6u;
    order(WALK_OP_START, &plan);
    sim_run(12u * PERIOD);
    assert(g.answers == 2u);
    walk_plan again = plan;
    again.pick |= WALK_DSP_ONLY << 8;
    memset(&g_p, 0, sizeof g_p);
    memset(&g, 0, sizeof g);
    g.behind = INT32_MIN;
    g_stop_when = 0u;
    order(WALK_OP_START, &again);
    g_sim.end = UINT64_MAX;
    sim_run(14u * PERIOD);
    say("again, without samples");
    assert(g_dsp.boots == 1u && g.windows >= 8u && g.only == g.windows && g.right == g.words && g.words >= 8u * 192u && !g.flags);

    /* the link: samples, then the DSP; another modulation, and samples until that is known; the DSP's death, and samples for good */
    static walk_link link;
    const walk_sink sink = { 0 };
    fresh();
    model_stage(0);
    g_change = g_begin + 25u * PERIOD;
    g_dsp.die_at = g_begin + 60u * PERIOD + 70000u;
    assert(walk_link_open(&link, WALK_F_PAIR8, 0u, walk_receiver_radio(), &sink) == 0);
    link.use_dsp = 1;
    g_link = &link;
    order(WALK_OP_START, &link.track.plan);
    sim_run(80u * PERIOD);
    say("the link");
    printf("    windows by what was decoded, 0: samples, 1 QPSK, 3 64QAM: %s\n", g_log);
    /* 64QAM by the DSP, a few windows of words that are no use, samples, QPSK by the DSP, samples */
    const char *a = strchr(g_log, '3'), *b = strchr(g_log, '1');
    assert(a && b && a - g_log <= 10 && b > a && b[-1] == '0' && strchr(b, '0') && !strchr(b, '3'));
    assert(strspn(a, "3") >= 15u + WALK_DSP_PATIENCE && strspn(b, "1") >= 25u && strspn(strchr(b, '0'), "0") >= 10u && !strpbrk(strchr(b, '0'), "13"));
    assert(g.is == WALK_DSP_IS_DEAD && link.bursts + 12u > g.windows && g_dsp.boots == 1u);
    walk_link_close(&link);

    /* the DSP takes over, and gives back, long after the last window was moved: the place that the plan names is then over for more than half of the timer's 1024 ms,
     * and must not be taken for one that is still to come */
    fresh();
    model_stage(0);
    g_dsp_from = 90u;
    g_dsp.die_at = g_begin + 180u * PERIOD + 70000u;
    assert(walk_link_open(&link, WALK_F_PAIR8, 0u, walk_receiver_radio(), &sink) == 0);
    g_link = &link;
    order(WALK_OP_START, &link.track.plan);
    sim_run(260u * PERIOD);
    say("the link, later");
    assert(g.only >= 80u && g.is == WALK_DSP_IS_DEAD && g.windows >= 250u);
    walk_link_close(&link);
    free(g_w.data);
    printf("walk_dsp_test: OK\n");
    return 0;
}
