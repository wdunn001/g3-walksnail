/*
 * avatar_engine_lib.c: the AP's scheduler (dsp/m7/avatar_engine.h) as a library for dsp/ceva/build_avatar_dsp.py, which has the DSP in a simulator. Time runs
 * here: a look costs so much, and a job is over when the simulator says that it takes so long.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "avatar_dsp.h"
#include "avatar_rx.h"
#include "avatar_sim.h"
#include "tg_walksnail_contract.h"
#include "walk_stream.h"

typedef double (*job_fn)(uint32_t op, int64_t now);              /* does it; returns the samples that it takes */
typedef void (*samples_fn)(avatar_ci16 *to, uint32_t index, uint32_t n, uint32_t kind, uint32_t word, int64_t now);

static uint8_t g_dmem[0x7e000], g_new[0x7e000];                  /* new: written by the M7 since the last job */
static uint32_t g_shared[0x10000 / 4 * 2];                       /* the bounce buffers */
static int64_t g_now, g_done;
static uint32_t g_place, g_look;
static job_fn g_job;
static samples_fn g_samples;

static uint32_t now(void) { return (uint32_t)(g_now % WALK_STREAM_WRAP); }
static void put(uint32_t at, uint32_t v) { memcpy(g_dmem + at, &v, 4), memset(g_new + at, 1, 4); }
static uint32_t get(uint32_t at);
static volatile uint32_t *shared(uint32_t at) { return g_shared + (at - (uint32_t)TG_S2DSP_STREAM_BOUNCE_BASE) / 4; }

#define ENG_PUT(at, v) put(at, v)
#define ENG_GET(at) get(at)
#define ENG_NOW() now()
#define ENG_PLACE() g_place
#define ENG_SAMPLES(to, index, n, kind, word) g_samples(to, index, n, kind, word, g_now)
#define ENG_SHARED(at) shared(at)
#define ENG_BARRIER() ((void)0)
#define ENG_CYCLES() ((uint32_t)g_now)
#include "../dsp/m7/avatar_engine.h"

enum { PLAN = 500 }; /* samples that the M7 takes for a row's turns: 22 us, a guess on the high side */
static engine g_e;
static uint32_t get(uint32_t at) {
    uint32_t v;
    memcpy(&v, g_dmem + at, 4);
    return at == AD_MB_OP && v && g_now < g_done ? v : at == AD_MB_OP ? 0u : v;
}

uint8_t *engine_test_dmem(void) { return g_dmem; }
uint8_t *engine_test_new(void) { return g_new; }
uint32_t *engine_test_shared(void) { return g_shared; }
void engine_test_init(uint32_t place, uint32_t look, job_fn job, samples_fn samples) {
    engine_init(&g_e);
    g_place = place, g_look = look, g_job = job, g_samples = samples, g_now = 0;
}
/* A burst's window that begins at sample `at`. Returns the time when it is over. `seek`: samples that finding the start takes the M7 */
int64_t engine_test_burst(int64_t at, int64_t until, uint32_t dsp, uint32_t wide, uint32_t seek, uint32_t seq) {
    const engine_burst b = { .at = (uint32_t)(at % WALK_STREAM_WRAP), .until = (uint32_t)(until % WALK_STREAM_WRAP), .seq = seq, .dsp = dsp, .wide = wide };
    if (g_now < at) g_now = at;
    engine_begin(&g_e, &b);
    for (;;) {
        const uint32_t was = g_e.job_at;
        const int state = g_e.state, planned = g_e.planned, over = engine_step(&g_e);
        g_now += g_look;
        if (!planned && g_e.planned) g_now += PLAN;
        if (state == ENG_SEEK && g_e.state != ENG_SEEK) g_now += seek;
        if (g_e.job && g_e.job_at != was) g_done = g_now + (int64_t)g_job(g_e.job, g_now);
        if (over || g_now > until + 1000000) return g_now;
    }
}
int engine_test_block(uint32_t *slot) {
    if (!g_e.outs) return 0;
    *slot = engine_slot_at(g_e.out[g_e.outs_first]) - (uint32_t)TG_S2DSP_STREAM_BOUNCE_BASE;
    g_e.outs_first = (g_e.outs_first + 1u) % AD_SLOTS, g_e.outs--;
    return 1;
}
void engine_test_says(uint32_t out[4]) { out[0] = g_e.dead, out[1] = g_e.lost, out[2] = g_e.dropped, out[3] = g_e.l.start; }

/* A burst with a start signal, its first sample at x[at], one antenna's samples. out: the data bytes */
void engine_test_air(int mod, int ports, int off, double snr, double carrier, double ppm, int at, uint64_t seed, avatar_ci16 *x, int n, uint8_t *data) {
    static sim_burst b;
    static cpx *out[2];
    sim_rng rng = { seed, 0, 0 };
    for (int p = 0; p < 2; p++) if (!out[p]) out[p] = calloc(AVATAR_BURST, sizeof **out);
    memset(&b, 0, sizeof b);
    b.mod = (avatar_mod)mod, b.ports = ports;
    sim_random(&b, &rng);
    sim_send(&b, &rng, out);
    for (int p = 0; p < ports; p++) if (off >> p & 1) memset(out[p], 0, AVATAR_BURST * sizeof **out);
    sim_path way;
    sim_path_plain(&way, snr);
    way.at = at, way.carrier_hz = carrier, way.ppm = ppm;
    avatar_ci16 *const ant[1] = { x };
    sim_receive(&way, ports, out, &rng, 1, ant, n);
    memcpy(data, b.data, sizeof b.data);
}
/* The reference receiver, as the DSP does it: one antenna, no second try, soft values up to 127 */
int engine_test_reference(const avatar_ci16 *x, int n, int from, int to, int mod, int ports, uint64_t good[4], uint8_t *data, int32_t lock[6]) {
    static avatar_burst b;
    const avatar_ci16 *const ant[1] = { x };
    avatar_config cfg = avatar_config_usual(1);
    avatar_found f;
    cfg.again = 0, cfg.limit = 127, cfg.mod = mod, cfg.ports = ports;
    if (!avatar_find(ant, 1, n, from, to, &f) || avatar_receive(&b, &cfg, ant, n, &f) < 0) return -1;
    for (int k = 0; k < 4; k++) good[k] = b.block[k].good, memcpy(data + k * AVATAR_BLOCK_BYTES_MAX, b.block[k].data, AVATAR_BLOCK_BYTES_MAX);
    const int32_t v[6] = { f.at, b.lock.start, b.lock.step, b.lock.up, b.lock.dc[0].i, b.lock.dc[0].q };
    memcpy(lock, v, sizeof v);
    return b.off;
}
