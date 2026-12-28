/*
 * walk_track_test.c — walk_track.c against senders with clocks and habits of their own: windows as the radio would cut them, and what
 * a search in them would find.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "walk_track.h"

/* The radio's side: the plan's grid, whole windows only */
typedef struct { walk_plan p; double at; double now; } grid;
static void take(grid *g, const walk_plan *p) {
    g->p = *p;
    const double each = p->period + p->period_256 / 256.0;
    if (p->at == WALK_AT_NOW) g->at = g->now + 4096;
    else {
        const double turns = floor(g->now / WALK_STREAM_WRAP);
        g->at = p->at + turns * WALK_STREAM_WRAP;
        if (g->at > g->now + WALK_STREAM_WRAP / 2.0) g->at -= WALK_STREAM_WRAP;
        if (g->at < g->now - WALK_STREAM_WRAP / 2.0) g->at += WALK_STREAM_WRAP;
    }
    while (g->at < g->now) g->at += each;
}

typedef struct { const char *name; double ppm, jitter, miss, first; int beacon; int gone_from, gone_to, jump_at; } sender;

static void run(const sender *s) {
    walk_track t;
    walk_track_init(&t, WALK_F_PAIR8, 0u);
    grid g = { .now = 21000000.0 };
    take(&g, &t.plan);
    const double each = WALK_PERIOD_256 / 256.0 * (1 + s->ppm * 1e-6);
    double first = g.now + s->first * each;
    int whole = 0, seen = 0, locked_at = -1, lost = 0, worst = 0;
    for (int k = 0; k < 3000; k++) {
        if (s->jump_at && k == s->jump_at) first += each * 0.37;
        const uint32_t at = (uint32_t)fmod(floor(g.at / 128) * 128, WALK_STREAM_WRAP), n = g.p.chunks * WALK_CHUNK;
        const double from = floor(g.at / 128) * 128;
        const int silent = k >= s->gone_from && k < s->gone_to;
        /* the start signal in the window, and the beacon 28850 samples before each */
        int found = -1, best = 0, lo, hi;
        walk_track_where(&t, at, n, &lo, &hi);
        for (double b = first + ceil((from - first - 2 * each) / each) * each; b < from + n; b += each) {
            const double shift = s->jitter * (rand() / (double)RAND_MAX * 2 - 1);
            const int place = (int)lround((b + shift - from) / 64) * 64, call = place - 28850 / 64 * 64;
            const int there = !silent && rand() / (double)RAND_MAX >= s->miss;
            if (there && place >= lo && place < hi && best < 2) found = place, best = 2;
            if (s->beacon && call >= lo && call < hi && best < 1) found = call, best = 1;
            if (there && b >= from && b + WALK_BURST <= from + n) seen++;
        }
        g.now = from + n;
        const int changed = walk_track_window(&t, at, n, found);
        assert(walk_plan_ok(&t.plan) && t.plan.chunks == WALK_BURST_CHUNKS && t.plan.format == WALK_F_PAIR8);
        const double each_plan = g.p.period + g.p.period_256 / 256.0;
        if (changed) take(&g, &t.plan);
        else g.at += each_plan;
        const int now = walk_track_locked(&t);
        if (now && locked_at < 0) locked_at = k;
        if (now && best == 2) {
            whole++;
            const int off = abs(found - WALK_BEFORE);
            if (off > worst) worst = off;
        }
        lost += !now && locked_at >= 0;
    }
    printf("%-28s locked at window %d, %d whole bursts, %d locked, at most %d samples from its place, %d windows not locked after that, %u searches, %.1f ppm\n", s->name, locked_at, seen, whole, worst, lost,
           t.searches, (t.period / (double)WALK_PERIOD_256 - 1) * 1e6);
    assert(locked_at >= 0 && locked_at < 12);
    if (!s->gone_to && !s->jump_at) {
        assert(!lost && t.searches == 1u && seen > 2980 * (1 - s->miss) - 60);
        assert(worst < WALK_SHIFT_MIN + 256 + s->jitter * 2);
    } else assert(walk_track_locked(&t) && lost < 90 && t.searches == (s->gone_to ? 2u : 1u));
    if (!s->miss) assert(fabs((t.period / (double)WALK_PERIOD_256 - 1) * 1e6 - s->ppm) < 25 + s->jitter);
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const sender k[] = {
        { "steady", 0, 0, 0, 0.3, 0, 0, 0, 0 }, { "40 ppm fast", -40, 0, 0, 0.9, 0, 0, 0, 0 }, { "100 ppm slow, 1 us jitter", 100, 22, 0, 0.55, 0, 0, 0, 0 },
        { "a third is not heard", 20, 22, 0.33, 0.1, 0, 0, 0, 0 }, { "a loud beacon", 20, 22, 0, 0.6, 1, 0, 0, 0 }, { "beacon, a fifth missing", 20, 22, 0.2, 0.2, 1, 0, 0, 0 },
        { "silent for 0.5 s", 20, 22, 0, 0.6, 0, 1000, 1070, 0 }, { "moves within its period", 20, 22, 0, 0.6, 0, 0, 0, 1500 },
    };
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) run(&k[i]);
    /* wherever in its period it begins */
    int n = 0;
    for (double f = 0; f < 1; f += 0.02, n++) {
        const sender s = { "anywhere", 10, 5, 0, f, 1, 0, 0, 0 };
        run(&s);
    }
    printf("walk_track_test: OK\n");
    return 0;
}
