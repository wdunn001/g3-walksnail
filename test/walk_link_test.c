/*
 * walk_link_test.c — video all the way: an H.265 file sent as Avatar bursts (avatar_sim.c), as 8-bit samples in the ring of walk_radio_sim.h,
 * fetched by the AP firmware, followed and unpacked by walk_link.c, decoded by the receiver: the same bytes come out.
 *
 * walk_link_test FILE.h265 [DIR]: also recordings of all that into DIR, read again
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_radio_sim.h"

#include <math.h>

#include "avatar_dsp_model.h"
#include "avatar_sim.h"
#include "avatar_stream.h"
#include "walk_link.h"
#include "walk_record.h"

enum { PERIOD = 160452, FIRST = 14 /* periods without video, to be found in */, ALL = 400 };

static uint8_t g_v[1 << 20], g_got[1 << 20];
static size_t g_n, g_len, g_at;
static void on_unit(void *c, const uint8_t *p, size_t n, int key) { (void)c, (void)key; memcpy(g_got + g_len, p, n), g_len += n; }

typedef struct { const char *name; avatar_mod mod; uint32_t format, pick; int ports; double snr, ppm, carrier; int dsp; double slow; } trial; /* dsp: 1: it takes over, 2: it decodes besides the samples */
static const trial *g_t;
static sim_rng g_rng;
static uint64_t g_begin;
static uint8_t g_seq;
static int g_burst, g_done_at;

/* What four antennas get in period k; made in order, once */
static uint8_t (*g_air)[8];
static void next_period(int k) {
    static cpx *out[2];
    static avatar_ci16 *x[4];
    for (int q = 0; q < 2 && !out[q]; q++) out[q] = calloc(AVATAR_BURST, sizeof **out);
    for (int a = 0; a < 4 && !x[a]; a++) x[a] = calloc(PERIOD, sizeof **x);
    static sim_burst b;
    memset(&b, 0, sizeof b);
    b.mod = g_t->mod, b.ports = g_t->ports;
    const size_t room = (size_t)avatar_mod_words(g_t->mod) * 140;
    for (int j = 0; j < AVATAR_BLOCKS; j++, g_seq++) {
        uint8_t pay[AVATAR_PAYLOAD_MAX] = { 0 };
        const size_t vn = k < FIRST ? 0 : g_n - g_at < room ? g_n - g_at : room;
        memcpy(pay, g_v + g_at, vn);
        g_at += vn;
        for (size_t p = 0; p < room / 280; p++) {
            const uint8_t head[8] = { g_seq, (uint8_t)(vn >> 8), (uint8_t)vn, 0, 0, 0, 0, 0x5a };
            memcpy(b.data[j] + 288 * p, head, 8), memcpy(b.data[j] + 288 * p + 8, pay + 280 * p, 280);
        }
    }
    if (g_at == g_n && !g_done_at) g_done_at = k + 6;
    sim_send(&b, &g_rng, out);
    sim_path way;
    sim_path_plain(&way, g_t->snr);
    way.at = 30000 + (int)lround(k * PERIOD * g_t->ppm * 1e-6), way.carrier_hz = g_t->carrier, way.ppm = g_t->ppm;
    for (int a = 0; a < 4; a++) way.path[0].gain[a][0] = cexp(I * (a + k)), way.path[0].gain[a][1] = cexp(I * (a + k + 1.5 - 0.3 * a));
    sim_receive(&way, g_t->ports, out, &g_rng, 4, x, PERIOD);
    for (int i = 0; i < PERIOD; i++) for (int a = 0; a < 4; a++) {
        const int16_t v[2] = { x[a][i].i, x[a][i].q };
        if (g_t->format == WALK_F_ONE16) {
            if (a < 2) memcpy(g_air[i] + 4 * a, v, 4);
        } else for (int c = 0; c < 2; c++) g_air[i][2 * a + c] = (uint8_t)(int8_t)(v[c] >> 4);
    }
}

static void air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
    for (uint32_t i = 0; i < n; i++) {
        const uint64_t s = sample + i - g_begin;
        const int k = (int)(s / PERIOD);
        if (k != g_burst) next_period(k), g_burst = k;
        memcpy(out[i], g_air[s % PERIOD], 8);
    }
    if (g_done_at && g_burst >= g_done_at) g_sim.end = 0;
}

static walk_parser g_p;
static walk_window g_w;
static walk_link g_link;
static unsigned g_plans;
static FILE *g_to;
static void order(uint32_t op, const walk_plan *p) {
    uint32_t m[4 + sizeof *p / 4u] = { FPVS_MAGIC, FPVS_CMD_STREAM, op, (uint32_t)sizeof *p };
    memcpy(m + 4, p, sizeof *p);
    sim_send_out(m, sizeof m);
}
static void host(const uint8_t *data, size_t n) {
    if (!walk_parse(&g_p, &g_w, data, n)) return;
    if (g_to) assert(fwrite(&g_w.head, 64, 1, g_to) == 1 && fwrite(&g_w.tail, 64, 1, g_to) == 1 && fwrite(g_w.data, 1, g_w.bytes, g_to) == g_w.bytes);
    if (walk_link_window(&g_link, &g_w)) order(WALK_OP_PLAN, &g_link.track.plan), g_plans++;
}

static void run(const trial *t, const char *dir, unsigned number) {
    char name[300] = "";
    if (dir) {
        snprintf(name, sizeof name, "%s/%u.wiq", dir, number);
        walk_rec h = { { WALK_FILE_MAGIC, WALK_FILE_VERSION, WALK_STREAM_HZ, 5805000u, t->format | t->pick << 8, 1000u, 1u, WALK_CHUNK } };
        walk_rec_seal(&h);
        g_to = fopen(name, "wb");
        assert(g_to && fwrite(&h, sizeof h, 1, g_to) == 1);
    }
    g_t = t;
    g_rng = (sim_rng){ 7, 0, 0 };
    g_len = g_at = 0, g_burst = -1, g_done_at = 0, g_seq = 200, g_plans = 0;
    memset(&g_p, 0, sizeof g_p);
    const uint64_t now = 3ull * WALK_STREAM_WRAP - 20u * 160452u; /* the timer wraps on the way */
    g_begin = now;
    sim_init(now, 54321u, air, host);
    if (t->format == WALK_F_ONE16) ((volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL)->ant_mask = 3u;
    const walk_sink sink = { .access_unit = on_unit };
    const uint32_t how = t->dsp == 2 ? (uint32_t)(t->mod - AVATAR_QPSK + 1) | (t->ports == 2 ? WALK_DSP_TWO : 0u) | WALK_DSP_ANT(t->format == WALK_F_PAIR8 ? 2u * t->pick : t->pick) : 0u;
    model_init();
    if (t->slow > 0) g_dsp.slow = t->slow;
    model_stage(0);
    assert(walk_link_open(&g_link, t->format, t->pick | how << 8, walk_receiver_radio(), &sink) == 0);
    g_link.use_dsp = t->dsp == 1;
    order(WALK_OP_START, &g_link.track.plan);
    sim_run((uint64_t)ALL * PERIOD);
    const uint32_t windows = g_p.windows, bursts = g_link.bursts;
    const int locked = walk_track_locked(&g_link.track);
    const double ppm = (g_link.track.period / (double)WALK_PERIOD_256 - 1) * 1e6;
    if (t->dsp) printf("    DSP: started %u times, %u windows, %u of %u words right, last block %d samples after a burst's end, flags %u\n", g_dsp.boots, g_link.dsp_windows, g_link.dsp_right,
                       g_link.dsp_words, g_link.dsp_behind, g_link.dsp_flags);
    if (t->dsp) assert(g_dsp.boots == 1 && g_dsp_is == WALK_DSP_IS_ON);
    if (t->dsp == 1) assert(g_link.dsp_windows + 12 > windows && !g_link.dsp_flags && g_link.dsp_right > g_link.dsp_words * 9 / 10);
    walk_link_close(&g_link);
    printf("%-26s %3d periods, %3u windows, %3u with a burst, %u plans, period %+.0f ppm, %zu of %zu bytes\n", t->name, g_burst, windows, bursts, g_plans, ppm, g_len, g_n);
    assert(locked && !g_p.lost && !g_p.broken && !g_p.cut);
    assert(g_len == g_n && !memcmp(g_got, g_v, g_n));
    if (!dir) return;
    /* the same from the recording */
    fclose(g_to);
    g_to = NULL;
    FILE *f = fopen(name, "rb"), *out = tmpfile();
    walk_decode_result r;
    assert(f && out && walk_decode_file(f, out, &r) == 0 && r.bursts >= bursts && r.bytes == g_n);
    rewind(out);
    assert(fread(g_got, 1, g_n + 1, out) == g_n && !memcmp(g_got, g_v, g_n));
    if (t->dsp != 1) assert(r.how == ((uint32_t)(t->mod - AVATAR_QPSK + 1) | (t->ports == 2 ? WALK_DSP_TWO : 0u)));
    printf("    from %s: %u windows, %.0f us each here\n", name, r.windows, r.mean_us);
    if (t->dsp == 2) {
        walk_compare_result c;
        rewind(f);
        assert(walk_compare_file(f, NULL, &c) == 0);
        printf("    compared: %u bursts, %u only in C, %u only by the DSP; %u words, %u right in both, %u only by the DSP, %u only in C, %u without a turn; flags %u\n", c.bursts, c.dsp_missed, c.c_missed,
               c.words, c.both, c.dsp_only, c.c_only, c.no_turn, c.flags);
        assert(c.bursts + 3 > bursts && c.both > c.words * 9 / 10 && !c.different && !c.lock_differs && !c.dsp_only);
    }
    fclose(f);
    fclose(out);
}

int main(int argc, char **argv) {
    assert(argc > 1);
    setvbuf(stdout, NULL, _IOLBF, 0);
    FILE *f = fopen(argv[1], "rb");
    assert(f);
    g_n = fread(g_v, 1, sizeof g_v, f);
    fclose(f);
    g_w.room = WALK_WINDOW_BYTES;
    g_w.data = malloc(g_w.room);
    g_air = malloc(PERIOD * sizeof *g_air);
    const trial k[] = {
        { "QPSK, antennas 0 and 1", AVATAR_QPSK, WALK_F_PAIR8, 0, 1, 7, 10, 2000, 0, 1 }, { "16QAM, 2 ports, 2 and 3", AVATAR_QAM16, WALK_F_PAIR8, 1, 2, 12, -20, -8000, 0, 1 },
        { "64QAM, four antennas", AVATAR_QAM64, WALK_F_QUAD8, 0, 1, 14, 5, 500, 0, 1 }, { "QPSK, antenna 3 alone", AVATAR_QPSK, WALK_F_ONE8, 3, 1, 10, 0, 0, 0, 1 },
        { "16QAM, antenna 1, 16 bits", AVATAR_QAM16, WALK_F_ONE16, 1, 1, 16, 30, 1000, 0, 1 },
        /* the DSP from the first decoded burst on, without samples; and besides them */
        { "QPSK, DSP", AVATAR_QPSK, WALK_F_PAIR8, 0, 1, 12, 10, 2000, 1, 1 }, { "16QAM, 2 ports, DSP", AVATAR_QAM16, WALK_F_PAIR8, 1, 2, 20, -20, -8000, 1, 1 },
        { "64QAM, DSP", AVATAR_QAM64, WALK_F_QUAD8, 0, 1, 27, 5, 500, 1, 1 }, { "64QAM, 16 bits, both", AVATAR_QAM64, WALK_F_ONE16, 1, 1, 27, 5, 500, 2, 1 },
        { "QPSK, antenna 3, both", AVATAR_QPSK, WALK_F_ONE8, 3, 1, 14, 5, 500, 2, 1 },
    };
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) run(&k[i], argc > 2 ? argv[2] : NULL, i);
    free(g_w.data);
    free(g_air);
    printf("walk_link_test: OK\n");
    return 0;
}
