/*
 * avatar_lead_test.c: the M7's part of a burst (include/avatar_lead.h) against the reference receiver, number for number.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "avatar_lead.h"
#include "avatar_rx.h"
#include "avatar_sim.h"

enum { ROOM = 131072 };
static avatar_burst g_b;

/* The transforms of avatar_lock_on(), from the lead's two windows: what the DSP does */
static void responses(const avatar_lead *l, const avatar_ci16 *x, avatar_ci16 cir[3][1024]) {
    avatar_ci16 sum[1024] = { { 0, 0 } }, bins[1024], one[1024];
    for (int half = 0; half < 2; half++) {
        avatar_turns t;
        lead_sum_turns(l, half, &t);
        for (int k = 0; k < (half ? 1024 : 2048); k++) {
            const avatar_ci16 s = x[lead_sum_window(l, half) + k];
            const avatar_ci16 v = { avatar_clip(lead_scaled(s.i, l->up) - l->dc.i, 16383), avatar_clip(lead_scaled(s.q, l->up) - l->dc.q, 16383) };
            const avatar_ci16 y = avatar_mulc(v, avatar_turns_at(&t, k));
            sum[k % 1024].i = (int16_t)(sum[k % 1024].i + (y.i >> 2)), sum[k % 1024].q = (int16_t)(sum[k % 1024].q + (y.q >> 2));
        }
    }
    avatar_fft(sum, bins, 1024);
    for (int w = -1; w <= 1; w++) {
        memset(one, 0, sizeof one);
        for (int c = 0; c < AVATAR_START_TONES; c++) {
            const int k = c < 432 ? c - 432 : c - 431, s = avatar_phy_get()->start[c];
            const avatar_ci16 v = bins[(k + 1 + w) & 1023];
            one[k & 1023] = (avatar_ci16){ avatar_wrap(s * v.q), avatar_wrap(s * v.i) };
        }
        avatar_fft(one, cir[w + 1], 1024);
    }
}

static uint64_t some(sim_rng *r) {
    uint64_t v = 0;
    for (int k = 0; k < 8; k++) v = v << 8 | sim_byte(r);
    return v;
}

static void one(avatar_mod mod, int ports, double snr, double carrier, double ppm, uint64_t seed) {
    static cpx *out[2];
    static avatar_ci16 *x[4];
    static sim_burst b;
    for (int q = 0; q < 2 && !out[q]; q++) out[q] = calloc(AVATAR_BURST, sizeof **out);
    for (int a = 0; a < 4 && !x[a]; a++) x[a] = calloc(ROOM, sizeof **x);
    sim_rng rng = { seed, 0, 0 };
    memset(&b, 0, sizeof b);
    b.mod = mod, b.ports = ports;
    sim_send(&b, &rng, out);
    sim_path way;
    sim_path_plain(&way, snr);
    way.at = 5120 + (int)(seed * 97 % 900) - 450, way.carrier_hz = carrier, way.ppm = ppm;
    sim_receive(&way, ports, out, &rng, 1, x, ROOM);
    const avatar_ci16 *ant[1] = { x[0] };

    avatar_found f;
    avatar_lead l = { .ports = ports };
    const int found = avatar_find(ant, 1, ROOM, 5120 - 1024, 5120 + 1024, &f);
    assert(lead_find(&l, x[0], 5120 - 1024, 32) == found);
    if (!found) return;
    assert(l.at == f.at && l.metric == f.metric && l.lag == f.lag && l.power == f.power);
    g_b.cfg = avatar_config_usual(1);
    g_b.cfg.ports = ports;
    const int locked = avatar_lock_on(&g_b, ant, ROOM, &f);
    static avatar_ci16 cir[3][1024];
    lead_level(&l, x[0]);
    responses(&l, x[0], cir);
    const avatar_ci16 *const c[3] = { cir[0], cir[1], cir[2] };
    assert(lead_lock(&l, c) == locked);
    if (locked) return;
    assert(l.start == g_b.lock.start && l.step == g_b.lock.step && l.up == g_b.lock.up && l.dc.i == g_b.lock.dc[0].i && l.dc.q == g_b.lock.dc[0].q);
    assert(l.peak == g_b.lock.peak && l.mean == g_b.lock.mean);
    for (int r = 0; r < AVATAR_SYMBOLS; r++) {
        avatar_row_plan p;
        avatar_turns carrier, delay;
        avatar_burst *const k = &g_b;
        static avatar_burst was;
        was = g_b;
        avatar_row_next(&was, r, &p);
        assert(lead_row(&l, r, &carrier, &delay) == p.window);
        assert(!memcmp(&carrier, &p.carrier, sizeof carrier) && !memcmp(&delay, &p.delay, sizeof delay));
        avatar_row(k, ant, ROOM, r);
        if (r < AVATAR_SEEN - 1) continue;
        if (r == AVATAR_SEEN - 1) avatar_layout(k), assert(k->ports == ports);
        for (int s = r == AVATAR_SEEN - 1 ? 0 : r; s <= r; s++) {
            avatar_ci32 half[2];
            avatar_pilots(k, s);
            if (s < avatar_follow_lag(k)) continue;
            assert(lead_lag(&l) == avatar_follow_lag(k));
            avatar_follow_sums(k, s, half);
            avatar_follow_by(k, half);
            lead_follow(&l, half);
            assert(l.step == k->step && l.rate == k->rate && l.late == k->late && l.phase == k->phase);
        }
    }
}

int main(void) {
    sim_rng rng = { 5, 0, 0 };
    /* the divisions */
    for (int n = 0; n < 300000; n++) {
        const uint64_t a = some(&rng) >> (n % 64);
        const uint32_t d = (uint32_t)(some(&rng) >> 32 >> (n / 64 % 31)) | 1u;
        assert(lead_div(a, d) == a / d);
        assert(lead_div_to_0((int64_t)a, d) == (int64_t)a / (int64_t)d || (int64_t)a == INT64_MIN);
    }
    for (int ports = 1; ports <= 2; ports++) {
        for (int slow = 3; slow <= 4; slow++) {
            for (int n = 0; n < 100000; n++) {
                const int32_t tilt = (int32_t)(some(&rng) >> 32);
                assert((int32_t)((int64_t)tilt * 2048 / (864 * 256 * 3 * ports * (1 << slow))) == tilt / (108 * 3 * ports * (1 << slow)));
            }
        }
        for (int r = 0; r < AVATAR_SYMBOLS; r++) {
            assert(lead_pilot(ports, r) == 3 * avatar_grid_first(ports, r) + 2);
            for (int m = 0; m < 2 && ports == 2; m++) assert(lead_port_pilot(r, avatar_pilot_port(r, m)) == 3 * avatar_grid_first(2, r) + 2 + 9 * m);
        }
    }
    for (uint64_t seed = 1; seed <= 12; seed++) {
        for (int ports = 1; ports <= 2; ports++) {
            one(AVATAR_QPSK, ports, 9, 9000.0 - 1500.0 * (double)seed, 20, seed);
            one(AVATAR_QAM64, ports, 25, 40000.0 - 6000.0 * (double)seed, -30, seed + 100);
            one(AVATAR_QPSK, ports, -20, 0, 0, seed + 200); /* nothing to be found, or little */
        }
    }
    printf("avatar_lead_test: OK\n");
    return 0;
}
