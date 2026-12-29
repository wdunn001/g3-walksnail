/*
 * sitl_walk.c: a run of the Walksnail path from the transmitter's H.265 to the goggles' video plane, in simulated time (docs/sitl.md).
 *
 *   sitl_walk VIDEO.h265 [--decoder=c|pipe:COMMAND] [--out=DIR] [--beacons=FILE] [NAME=VALUE | SECONDS:NAME=VALUE ...]
 *
 * The path: sitl_vtx.c, avatar_sim.c (waveform), sitl_air.c, the radio's sample ring with the L1C and AP programs on it, USB, walk_link.c, the decoder,
 * walk_pipeline.c. The last line of the output is JSON with what came of it. With --out: rx.h265 (what the video plane got), sent.ivf and rx.ivf (with times),
 * osd.txt, events.txt.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "../walk_radio_sim.h"

#include "../avatar_dsp_model.h"

#include <math.h>
#include <unistd.h>

#include "sitl.h"

#include "avatar_stream.h"
#include "fpvos_osd_link.h"
#include "video_out.h"
#include "walk_bridge.h"
#include "walk_link.h"
#include "walk_pipeline.h"
#include "walk_track.h"

enum { BEFORE_CALL = 28852 + 512, KEPT = 16, QUEUE = 16 };

static sitl_cfg g_cfg;
static struct { double at; const char *text; int done; } g_event[256];
static int g_events;
static sitl_video g_video;
static sitl_vtx g_vtx, g_other;
static sitl_air *g_air;
static uint64_t g_from;                      /* the sample of time 0 */
static double g_next, g_next_other, g_first; /* bursts' first samples */
static double g_khz;                         /* what the radio is tuned to */
static sitl_burst g_sent[KEPT];              /* the last ones, by number */
static sitl_burst g_strange[KEPT];           /* and the other transmitter's */
static int g_stranges;
static double g_sent_at[KEPT];
static FILE *g_f_rx, *g_f_ivf, *g_f_sent, *g_f_osd, *g_f_events;

/* what came of it */
static struct {
    uint32_t on_air, video_bursts, empties, repeats;         /* sent */
    uint32_t dsp_windows, dsp_words, dsp_right, dsp_flags;
    int dsp_behind;          /* samples */
    uint32_t windows, found, false_starts, plans, searches, locks, restarts, host_dropped, lost, broken, cut, skipped, usb_lost;
    uint32_t bursts, words, words_good, words_false, words_other, blocks, blocks_bad;       /* decoded */
    uint32_t pictures, whole, bad_nals, late_nals, mixed, missing_nals, cut_nals, foreign_nals, torn, hurt_keys, refused;
    uint32_t osd, osd_false;
    double first_lock, first_picture, last_whole, gap, gap_at, latency_sum, latency_max;
    double lock_lost;
    uint64_t bytes;
} R;

static double seconds(uint64_t sample) { return (double)(int64_t)(sample - g_from) / SITL_HZ; }
static double now_s(void) { return seconds(g_sim.now); }
static double g_done_s;                      /* when the decoder is through with what it is doing */

static void event(const char *what) {
    if (g_f_events) fprintf(g_f_events, "%.4f %s\n", now_s(), what);
}

/* ---- the video plane ---- */

static int g_closing; /* the receiver is told that no more comes: then it cannot know that its last NAL unit is not all there */
static int64_t g_last = -1; /* the last NAL unit that came out, by its number since the beginning */

static void ivf_head(FILE *f) {
    uint8_t h[32] = { 'D', 'K', 'I', 'F', 0, 0, 32, 0, 'H', 'E', 'V', 'C', 0, 5, 0xd0, 2 };
    const uint32_t rate = 1000000, one = 1;
    memcpy(h + 16, &rate, 4), memcpy(h + 20, &one, 4);
    fwrite(h, 1, 32, f);
}
static void ivf_unit(FILE *f, const uint8_t *p, size_t n, double at) {
    const uint32_t size = (uint32_t)n;
    const uint64_t us = (uint64_t)(at * 1e6);
    fwrite(&size, 4, 1, f), fwrite(&us, 8, 1, f), fwrite(p, 1, n, f);
}

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui, int strips) {
    (void)codec, (void)width, (void)height, (void)hide_gui, (void)strips;
    event("video plane opened");
    return (fpvos_video_out *)&R;
}
void fpvos_video_close(fpvos_video_out *v) { (void)v; }

int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us) {
    (void)v, (void)pts_us;
    static sitl_nal n[4096];
    const int k = sitl_nals(au, len, n, 4096);
    /* the last NAL unit that has been sent whole or in part */
    const uint64_t round = g_vtx.sent / g_video.len, part = g_vtx.sent % g_video.len;
    int64_t top = 0;
    for (int lo = 0, hi = g_video.nals; lo < hi;) { const int m = (lo + hi) / 2; if (g_video.nal[m].at < part) lo = m + 1, top = lo; else hi = m; }
    top += (int64_t)round * g_video.nals - 1;
    int64_t picture = -1;
    int mixed = 0, right = 0;
    for (int i = 0; i < k; i++) {
        /* the newest one it can be: the video goes round and round. Parameter sets are the same in each key picture: theirs is the slice that follows */
        int64_t g = top;
        for (int j = i; j < k; j++) {
            const uint8_t *b = au + n[j].at + 2;
            if ((b[*b ? 1 : 2] >> 1 & 63) >= 32) continue;
            int64_t slice = top;
            while (slice > g_last && g_video.nal[slice % g_video.nals].hash != n[j].hash) slice--;
            if (slice > g_last) g = slice;
            break;
        }
        for (; g > g_last; g--) { const sitl_nal *s = &g_video.nal[g % g_video.nals]; if (s->hash == n[i].hash) break; }
        if (g <= g_last) {
            int64_t old = g_last;
            while (old >= 0 && old > g_last - g_video.nals && g_video.nal[old % g_video.nals].hash != n[i].hash) old--;
            if (old >= 0 && old > g_last - g_video.nals) R.late_nals++;
            else if (g_closing && i == k - 1) R.cut_nals++;
            else if (R.words_other) R.foreign_nals++; /* nothing in a block tells whose it is: the other transmitter's go in between ours */
            else {
                R.bad_nals++;
                char t[100];
                snprintf(t, sizeof t, "a NAL unit of %zu bytes that nobody sent", n[i].len);
                event(t);
            }
            continue;
        }
        const int gap = g - g_last > 1;
        R.missing_nals += (uint32_t)(g - g_last - 1);
        g_last = g;
        const int64_t p = g / g_video.nals * g_video.pictures + g_video.nal[g % g_video.nals].picture;
        if (picture >= 0 && p != picture) mixed |= gap ? 2 : 1; /* 2: the end of one and the beginning of the next are missing */
        picture = p, right++;
    }
    R.pictures++, R.bytes += len, R.mixed += (uint32_t)(mixed & 1), R.torn += mixed == 2;
    if (g_f_rx) fwrite(au, 1, len, g_f_rx);
    if (g_f_ivf) ivf_unit(g_f_ivf, au, len, g_done_s);
    if (picture < 0) return 0;
    const int whole = !mixed && right == k && right == g_video.picture_nals[picture % g_video.pictures];
    const double late = g_done_s - (g_vtx.camera + (double)picture / g_cfg.fps);
    if (whole) {
        R.whole++;
        if (R.first_picture < 0) R.first_picture = g_done_s;
        else if (g_done_s - R.last_whole > R.gap) R.gap = g_done_s - R.last_whole, R.gap_at = R.last_whole;
        R.last_whole = g_done_s;
        R.latency_sum += late;
        if (late > R.latency_max) R.latency_max = late;
    } else R.hurt_keys += g_video.key[picture % g_video.pictures];
    return 0;
}

void fpvos_osd_link_screen(fpvos_osd_link *l, const walk_osd_screen *s) {
    (void)l;
    int same = 0;
    for (int k = 0; k < 64; k++) same |= !memcmp(s, &g_vtx.osd[k], sizeof *s);
    R.osd++, R.osd_false += !same;
    if (!g_f_osd) return;
    fprintf(g_f_osd, "@%.3f\n", g_done_s);
    for (int r = 0; r < WALK_OSD_ROWS; r++) for (int c = 0; c < WALK_OSD_COLS; c++) if (s->cell[r][c]) fprintf(g_f_osd, "%d %d %d\n", r, c, s->cell[r][c]);
}

/* ---- what the receiver makes of the air, seen at its door to the stream ---- */

static void judge(const uint8_t *data, int words, uint64_t good) {
    R.blocks++, R.words += (uint32_t)words;
    R.bursts += R.blocks % 4 == 1;
    const uint64_t all = words == 64 ? ~0ull : (1ull << words) - 1;
    R.blocks_bad += good != all;
    if (good != all) {
        char t[120];
        snprintf(t, sizeof t, "block %u of a burst: %d of %d words right (sent last: number %d, seq %d, %d words)", (R.blocks - 1) % 4, __builtin_popcountll(good), words, g_vtx.number - 1,
                 g_sent[(g_vtx.number - 1) % KEPT].b.data[(R.blocks - 1) % 4][0], g_sent[(g_vtx.number - 1) % KEPT].words);
        event(t);
    }
    for (int w = 0; w < words; w++) {
        if (!(good >> w & 1)) continue;
        int same = 0;
        for (int k = 0; k < KEPT && !same; k++) for (int b = 0; b < AVATAR_BLOCKS && !same; b++) same = g_sent[k].words == words && !memcmp(g_sent[k].b.data[b] + 144 * w, data + 144 * w, 144);
        for (int k = 0; k < KEPT && !same; k++) for (int b = 0; b < AVATAR_BLOCKS && !same; b++) if (g_strange[k].words == words && !memcmp(g_strange[k].b.data[b] + 144 * w, data + 144 * w, 144)) same = 2;
        R.words_good++, R.words_false += !same, R.words_other += same == 2;
    }
}

void __real_avatar_stream_burst(avatar_stream *s, const uint8_t *const data[4], const int words[4], const uint64_t good[4]);
void __wrap_avatar_stream_burst(avatar_stream *s, const uint8_t *const data[4], const int words[4], const uint64_t good[4]);
void __wrap_avatar_stream_burst(avatar_stream *s, const uint8_t *const data[4], const int words[4], const uint64_t good[4]) {
    for (int k = 0; k < 4; k++) judge(data[k], words[k], good[k]);
    __real_avatar_stream_burst(s, data, words, good);
}

/* ---- the goggles' side ---- */

static const walk_receiver_ops *g_ops;
static walk_parser g_parser;
static walk_window g_w, g_wait[QUEUE];
static int g_waits, g_wait_first;
static double g_busy;
static walk_link g_link;
static walk_pipeline g_pipe;
static int g_was_locked;
static enum { BOOT, STOPPING, TUNING, TUNED, STARTING, RUNNING, FAILED } g_state;
static struct { uint8_t p[128]; uint32_t n; double at; } g_order[8];
static int g_orders;

static void order(const void *p, uint32_t n, double at) {
    assert(g_orders < 8);
    memcpy(g_order[g_orders].p, p, n), g_order[g_orders].n = n, g_order[g_orders++].at = at;
}
static void order_stream(uint32_t op, const walk_plan *p, double at) {
    uint32_t m[4 + sizeof *p / 4u] = { FPVS_MAGIC, FPVS_CMD_STREAM, op, p ? (uint32_t)sizeof *p : 0 };
    if (p) memcpy(m + 4, p, sizeof *p);
    order(m, p ? sizeof m : 16, at);
}
static void order_tune(double at) {
    const uint32_t mode = 5u | ((uint32_t)g_cfg.format == WALK_F_ONE16 ? 0u : WALK_TUNE_QUAD) | (g_cfg.gain >= 1000 ? 0u : WALK_TUNE_GAIN((int)g_cfg.gain));
    const uint32_t m[4] = { FPVS_MAGIC, FPVS_CMD_TUNE_5G, (uint32_t)g_cfg.rx_khz, mode };
    order(m, sizeof m, at);
    g_state = TUNING;
}

static uint64_t now_us(void) { return (uint64_t)(g_done_s * 1e6); }

static void link_begin(void) {
    walk_pipeline_init(&g_pipe, (fpvos_osd_link *)&R, 0u, now_us);
    const walk_sink sink = walk_pipeline_sink(&g_pipe);
    assert(walk_link_open(&g_link, (uint32_t)g_cfg.format, (uint32_t)g_cfg.pick, g_ops, &sink) == 0);
    g_link.use_dsp = g_cfg.dsp > 0;
    memset(&g_parser, 0, sizeof g_parser);
    g_waits = 0, g_busy = 0, g_was_locked = 0;
}
static void link_end(void) {
    g_done_s = now_s();
    R.lost += g_parser.lost, R.broken += g_parser.broken, R.cut += g_parser.cut, R.windows += g_parser.windows, R.searches += g_link.track.searches - 1;
    g_closing = 1;
    R.dsp_windows += g_link.dsp_windows, R.dsp_words += g_link.dsp_words, R.dsp_right += g_link.dsp_right, R.dsp_flags |= g_link.dsp_flags;
    if (g_link.dsp_behind > R.dsp_behind) R.dsp_behind = g_link.dsp_behind;
    walk_link_close(&g_link);
    R.refused += g_pipe.dropped;
    walk_pipeline_close(&g_pipe);
    g_closing = 0;
}

static void decode(const walk_window *w) {
    g_busy = now_s() + g_cfg.host_ms * 1e-3, g_done_s = g_busy;
    const int changed = walk_link_window(&g_link, w);
    if (w->head.w[WALK_H_SKIPPED] > R.skipped) R.skipped = w->head.w[WALK_H_SKIPPED];
    if (g_link.start >= 0) {
        /* is a burst there? */
        const double at = (double)(int64_t)(walk_window_sample(w) + (uint64_t)g_link.start);
        int there = 0;
        for (int k = 0; k < KEPT; k++) there |= g_sent[k].on && fabs(remainder(at - g_sent_at[k], WALK_STREAM_WRAP)) < 600;
        R.found += (uint32_t)there, R.false_starts += !there;
    }
    if (changed) order_stream(WALK_OP_PLAN, &g_link.track.plan, g_busy), R.plans++;
    const int locked = walk_track_locked(&g_link.track);
    if (locked && !g_was_locked) {
        R.locks++;
        if (R.first_lock < 0) R.first_lock = g_done_s;
        event("locked");
    }
    if (!locked && g_was_locked) event("lock lost");
    g_was_locked = locked;
}

static void copy_window(walk_window *to, const walk_window *w) {
    uint8_t *d = to->data;
    if (!d) d = malloc(WALK_WINDOW_BYTES);
    *to = *w, to->data = d;
    memcpy(d, w->data, w->bytes);
}

static void host(const uint8_t *data, size_t n) {
    uint32_t a[4] = { 0 };
    if (n >= 16) memcpy(a, data, 16);
    if (g_state == TUNING) {
        if (n == 16 && a[0] == FPVS_MAGIC && a[1] == FPVS_CMD_TUNE_5G) g_state = a[2] ? FAILED : TUNED;
        return;
    }
    if (g_state == TUNED) { /* the levels that follow */
        link_begin();
        order_stream(WALK_OP_START, &g_link.track.plan, now_s());
        g_state = STARTING;
        return;
    }
    if (g_state == RUNNING && n != 16 && g_cfg.usb_lose > 0 && sim_uniform(&g_other.rng) < g_cfg.usb_lose) { R.usb_lost++; return; }
    const int whole = walk_parse(&g_parser, &g_w, data, n);
    if (g_parser.ended) {
        g_parser.ended = 0;
        if (g_state == STARTING) g_state = g_parser.status ? FAILED : RUNNING;
        else if (g_state == STOPPING) link_end(), order_tune(now_s());
        else g_state = FAILED;
        return;
    }
    if (!whole || g_state != RUNNING) return;
    if (now_s() >= g_busy && !g_waits) decode(&g_w);
    else if (g_waits < (int)g_cfg.keep && g_waits < QUEUE) copy_window(&g_wait[(g_wait_first + g_waits++) % QUEUE], &g_w);
    else R.host_dropped++;
}

/* ---- time goes on ---- */

static void burst(sitl_vtx *x, const sitl_cfg *c, double at, int own) {
    static cpx *out[2];
    for (int q = 0; q < 2 && !out[q]; q++) out[q] = calloc(AVATAR_BURST, sizeof **out);
    static sitl_burst b;
    if (own) {
        sitl_vtx_burst(x, c, (at - (double)g_from) / SITL_HZ, &b);
        g_sent[b.number % KEPT] = b, g_sent_at[b.number % KEPT] = at;
        R.on_air += (uint32_t)b.on, R.empties += (uint32_t)(b.empty), R.repeats += (uint32_t)b.again, R.video_bursts += !b.empty && b.b.mod >= AVATAR_QPSK;
        if (!b.on) return;
    } else {
        memset(&b, 0, sizeof b);
        b.b.mod = AVATAR_QPSK, b.b.ports = 1;
        for (int k = 0; k < AVATAR_BLOCKS; k++) { uint8_t junk[2240]; for (int i = 0; i < 2240; i++) junk[i] = sim_byte(&x->rng); sitl_block(b.b.data[k], 16, x->seq++, NULL, 0, junk, 2240); }
        b.words = 16, g_strange[g_stranges++ % KEPT] = b;
    }
    sim_send(&b.b, &x->rng, out);
    if (own && c->jitter_us > 0) at += c->jitter_us * 1e-6 * SITL_HZ * sim_gauss(&x->rng);
    /* one transmitting antenna of a two-antenna signal sends all of the power; two share it */
    const int ports = b.b.ports == 2 && c->both > 0 ? 2 : 1;
    sitl_air_add(g_air, c, out, ports, AVATAR_BURST, at, ports == 2 ? sqrt(0.5) : own ? 1 : pow(10, c->other / 20), own);
}

static void events(double t) {
    for (int i = 0; i < g_events; i++) {
        if (g_event[i].done || t < g_event[i].at) continue;
        double none;
        g_event[i].done = 1;
        assert(sitl_cfg_set(&g_cfg, g_event[i].text, &none) == 0);
        event(g_event[i].text);
        g_sim.usb_bytes = (uint32_t)(256 * g_cfg.usb / 22.4);
    }
    if (g_state == RUNNING && g_cfg.rx_khz != g_khz) order_stream(WALK_OP_STOP, NULL, t), g_khz = g_cfg.rx_khz, g_state = STOPPING, R.restarts++;
}

static void air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const double t = seconds(sample);
    events(t);
    while ((double)sample + n >= g_next - BEFORE_CALL) {
        if (g_cfg.calls > 0) sitl_air_beacon(g_air, &g_cfg, g_next - BEFORE_CALL + 512);
        burst(&g_vtx, &g_cfg, g_next, 1);
        g_next = g_next + SITL_PERIOD * (1 + g_cfg.pace * 1e-6);
        if (g_vtx.number >= (int)g_cfg.bursts + 8) g_sim.end = 0;
    }
    while ((double)sample + n >= g_next_other - BEFORE_CALL) {
        if (g_cfg.other > -200) burst(&g_other, &g_cfg, g_next_other, 0);
        g_next_other += SITL_PERIOD * (1 + g_cfg.other_ppm * 1e-6);
    }
    sitl_air_tune(g_air, mb->center_khz);
    uint8_t steps[4];
    for (int a = 0; a < 4; a++) steps[a] = mb->gain_idx[a];
    sitl_air_take(g_air, &g_cfg, n, steps, mb->ant_mask == 3u, out);
    if (g_waits && t >= g_busy) { const int k = g_wait_first; g_wait_first = (k + 1) % QUEUE, g_waits--; decode(&g_wait[k]); }
    for (int i = 0; i < g_orders && !g_sim.out_len;) {
        if (g_order[i].at > t) { i++; continue; }
        sim_send_out(g_order[i].p, g_order[i].n);
        memmove(g_order + i, g_order + i + 1, (size_t)(--g_orders - i) * sizeof g_order[0]);
    }
    if (g_state == FAILED) g_sim.end = 0;
}

static uint64_t g_l1c_at;
static void l1c(void) {
    if (g_sim.now < g_l1c_at) return;
    g_l1c_at = g_sim.now + 100; /* 4.5 us */
    sitl_l1c_run();
}

/* ---- the DSP's real program, in a simulator in another process (sitl_dsp.py). Per job there go the words that the M7 wrote since the last one, and what the job
 * fetches from the ring; there come back what the M7 or the DMA would find ---- */

enum { M7_FROM = 0x100, M7_TO = 0x6c0 }; /* the M7 writes nowhere else */
static FILE *g_to_chip, *g_from_chip;
static void chip_open(const char *command) {
    int in[2], out[2];
    assert(!pipe(in) && !pipe(out));
    if (fork() == 0) {
        dup2(in[0], 0), dup2(out[1], 1);
        close(in[0]), close(in[1]), close(out[0]), close(out[1]);
        execl("/bin/sh", "sh", "-c", command, (char *)NULL);
        _exit(127);
    }
    close(in[0]), close(out[1]);
    g_to_chip = fdopen(in[1], "wb"), g_from_chip = fdopen(out[0], "rb");
}
static void told(void *to, size_t n) {
    if (fread(to, 1, n, g_from_chip) != n) fprintf(stderr, "sitl_walk: the DSP's simulator has ended\n"), exit(3);
}
static double chip_job(uint32_t op) {
    static uint32_t known[(M7_TO - M7_FROM) / 4], new[(M7_TO - M7_FROM) / 4][2];
    static int any;
    uint32_t n = 0;
    for (uint32_t i = 0; i < (M7_TO - M7_FROM) / 4; i++) {
        const uint32_t at = M7_FROM + 4 * i, v = dm(at);
        if (at == AD_MB_OP || at == AD_MB_JOBS || at == AD_MB_MAGIC || (any && known[i] == v)) continue;
        known[i] = v, new[n][0] = at, new[n++][1] = v;
    }
    any = 1;
    const int fetches = op == AD_OP_ROW || op == AD_OP_START || op == AD_OP_RESPOND;
    const uint32_t head[4] = { op, n, fetches ? dm(AD_FETCH + 4u) : 0u, fetches ? dm(AD_FETCH + 12u) : 0u };
    fwrite(head, sizeof head, 1, g_to_chip), fwrite(new, 8, n, g_to_chip);
    for (uint32_t k = 0; k < 2; k++) if (head[2 + k]) fwrite((const void *)(uintptr_t)dm(AD_FETCH + 8u * k), 1, head[2 + k], g_to_chip);
    fflush(g_to_chip);
    double samples;
    told(&samples, 8), told(g_dsp.out, sizeof g_dsp.out), told(&g_dsp.fails, 4), told(&g_dsp.tries, 4);
    if (op == AD_OP_PAIR) told(g_dsp.result, sizeof g_dsp.result);
    if (op == AD_OP_RESPOND) told(g_dsp.cir, sizeof g_dsp.cir);
    return samples;
}

int main(int argc, char **argv) {
    /* The radio's memory is mapped at its own addresses, from 0x40000000 on, and now and then the kernel puts the heap there: begin again with another one */
    if ((uintptr_t)sbrk(0) > 0x3e000000u) execv("/proc/self/exe", argv);
    const char *decoder = "c", *dir = NULL, *chip = NULL, *beacons = "docs/avatar/vectors/beacons.cs8";
    sitl_cfg_usual(&g_cfg);
    if (argc < 2 || sitl_video_load(&g_video, argv[1]) != 0) return fprintf(stderr, "usage: sitl_walk VIDEO.h265 [--decoder=...] [--out=DIR] [[SECONDS:]NAME=VALUE ...]\n"), 2;
    for (int i = 2; i < argc; i++) {
        double at;
        sitl_cfg trial = g_cfg;
        if (!strncmp(argv[i], "--decoder=", 10)) decoder = argv[i] + 10;
        else if (!strncmp(argv[i], "--out=", 6)) dir = argv[i] + 6;
        else if (!strncmp(argv[i], "--dsp=", 6)) chip = argv[i] + 6;
        else if (!strncmp(argv[i], "--beacons=", 10)) beacons = argv[i] + 10;
        else if (sitl_cfg_set(&trial, argv[i], &at) != 0) return fprintf(stderr, "sitl_walk: what is %s?\n", argv[i]), 2;
        else if (at < 0) g_cfg = trial;
        else if (g_events < 256) g_event[g_events].at = at, g_event[g_events++].text = strchr(argv[i], ':') + 1;
    }
    g_ops = sitl_stage(decoder);
    if (!g_ops) return fprintf(stderr, "sitl_walk: no decoder %s\n", decoder), 2;
    if (dir) {
        char name[400];
#define OPEN(f, n) snprintf(name, sizeof name, "%s/" n, dir), f = fopen(name, "wb"); if (!f) return perror(name), 2
        OPEN(g_f_rx, "rx.h265"); OPEN(g_f_ivf, "rx.ivf"); OPEN(g_f_sent, "sent.ivf"); OPEN(g_f_osd, "osd.txt"); OPEN(g_f_events, "events.txt");
        ivf_head(g_f_ivf), ivf_head(g_f_sent);
    }
    R.first_lock = R.first_picture = -1;
    g_w.room = WALK_WINDOW_BYTES, g_w.data = malloc(g_w.room);
    const uint64_t seed = (uint64_t)g_cfg.seed * 7919u;
    sim_rng dice = { seed, 0, 0 };
    /* the timer has any value, and starts again each 1.024 s of the run */
    g_from = 256u * (uint64_t)(sim_uniform(&dice) * WALK_STREAM_WRAP / 256) + WALK_STREAM_WRAP;
    g_next = g_first = (double)g_from + 60000 + sim_uniform(&dice) * 160000;
    g_next_other = g_next + (0.2 + 0.6 * sim_uniform(&dice)) * SITL_PERIOD;
    g_khz = g_cfg.rx_khz;
    sitl_vtx_init(&g_vtx, &g_video, seed + 1);
    sitl_vtx_init(&g_other, &g_video, seed + 2);
    g_air = sitl_air_new(g_from, seed + 3, beacons);
    /* memory that the L1C's program touches beside what the AP's does */
    sim_map(0x40000000u, 0x4000u), sim_map(0x40005000u, 0xfb000u), sim_map(0x48050000u, 0x20000u), sim_map(0xe000e000u, 0x1000u);
    g_sim_l1c = l1c;
    sim_init(g_from, (uint32_t)(sim_uniform(&dice) * 89600), air, host);
    if (g_cfg.dsp > 0) {
        model_init(), model_stage(0);
        g_dsp.slow = g_cfg.dsp_slow;
        if (chip) chip_open(chip), g_dsp.job = chip_job;
    }
    g_sim.usb_bytes = (uint32_t)(256 * g_cfg.usb / 22.4);
    S2_REG32(0x52000028u) = 0;
    sitl_l1c_boot();
    order_tune(0.004);
    sim_run((uint64_t)((g_cfg.bursts + 60) * SITL_PERIOD));
    const double end = now_s();
    const int state = g_state;
    if (g_state >= STARTING && g_state != FAILED) link_end();
    if (R.whole && end - R.last_whole > R.gap) R.gap = end - R.last_whole, R.gap_at = R.last_whole;
    const int64_t made = g_vtx.camera < 0 ? 0 : (int64_t)((end - g_vtx.camera) * g_cfg.fps);
    if (g_f_sent) for (int64_t p = 0; p < made; p++) {
        const int k = (int)(p % g_video.pictures);
        const size_t from = k ? g_video.picture_end[k - 1] : 0;
        ivf_unit(g_f_sent, g_video.bytes + from, g_video.picture_end[k] - from, g_vtx.camera + (double)p / g_cfg.fps);
    }
    FILE *const files[] = { g_f_rx, g_f_ivf, g_f_sent, g_f_osd, g_f_events };
    for (int i = 0; i < 5; i++) if (files[i]) fclose(files[i]);
    printf("{\"state\": %d, \"seconds\": %.3f, \"on_air\": %u, \"video_bursts\": %u, \"empty_bursts\": %u, \"repeated_bursts\": %u, ", state, end, R.on_air, R.video_bursts, R.empties, R.repeats);
    printf("\"windows\": %u, \"found\": %u, \"false_starts\": %u, \"plans\": %u, \"searches\": %u, \"locks\": %u, \"restarts\": %u, \"first_lock\": %.3f, ", R.windows, R.found, R.false_starts, R.plans, R.searches,
           R.locks, R.restarts, R.first_lock);
    printf("\"lost\": %u, \"broken\": %u, \"cut\": %u, \"skipped\": %u, \"usb_lost\": %u, \"host_dropped\": %u, ", R.lost, R.broken, R.cut, R.skipped, R.usb_lost, R.host_dropped);
    printf("\"bursts\": %u, \"blocks_bad\": %u, \"words\": %u, \"words_good\": %u, \"words_false\": %u, \"words_other\": %u, ", R.bursts, R.blocks_bad, R.words, R.words_good, R.words_false, R.words_other);
    printf("\"made\": %lld, \"pictures\": %u, \"whole\": %u, \"mixed\": %u, \"bad_nals\": %u, \"late_nals\": %u, \"missing_nals\": %u, \"cut_nals\": %u, \"foreign_nals\": %u, \"torn\": %u, \"refused\": %u, \"bytes\": %llu, ", (long long)made, R.pictures, R.whole, R.mixed,
           R.bad_nals, R.late_nals, R.missing_nals, R.cut_nals, R.foreign_nals, R.torn, R.refused, (unsigned long long)R.bytes);
    printf("\"camera\": %.3f, \"first_picture\": %.3f, \"gap\": %.3f, \"gap_at\": %.3f, \"last_picture\": %.3f, \"latency_ms\": %.2f, \"latency_most_ms\": %.2f, ", g_vtx.camera, R.first_picture, R.gap, R.gap_at, R.whole ? R.last_whole : -1,
           R.whole ? R.latency_sum / R.whole * 1e3 : -1, R.latency_max * 1e3);
    printf("\"dsp_windows\": %u, \"dsp_words\": %u, \"dsp_right\": %u, \"dsp_flags\": %u, \"dsp_boots\": %u, \"dsp_behind_ms\": %.2f, ", R.dsp_windows, R.dsp_words, R.dsp_right, R.dsp_flags, g_dsp.boots,
           R.dsp_behind / 22400.0);
    printf("\"osd_sent\": %u, \"osd\": %u, \"osd_false\": %u}\n", g_vtx.screens, R.osd, R.osd_false);
    return state == RUNNING ? 0 : 1;
}
