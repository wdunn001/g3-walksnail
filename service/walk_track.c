/*
 * walk_track.c — where the next burst comes (walk_track.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_track.h"

#include <stdlib.h>
#include <string.h>

static void search(walk_track *t) {
    const uint32_t step = (uint32_t)WALK_PERIOD_256 / 256u;
    t->known = t->sure = 0;
    t->hits = t->misses = 0u;
    t->period = WALK_PERIOD_256;
    t->searches++;
    t->plan.id++;
    t->plan.at = WALK_AT_NOW;
    t->plan.period = step + step / 4u;
    t->plan.period_256 = 0u;
}

void walk_track_init(walk_track *t, uint32_t format, uint32_t pick) {
    memset(t, 0, sizeof *t);
    t->plan.format = format;
    t->plan.pick = pick;
    t->plan.chunks = WALK_BURST_CHUNKS;
    search(t);
}

/* The start signal nearest to where one is expected: its number, by the last one that was seen */
static uint32_t expected(const walk_track *t, uint32_t near) {
    const int64_t gone = (int64_t)walk_diff(near, t->last) * 256;
    const int64_t n = gone >= 0 ? (gone + t->period / 2) / t->period : -((-gone + t->period / 2) / t->period);
    return walk_add(t->last, (uint32_t)((int64_t)WALK_STREAM_WRAP + n * t->period / 256));
}

void walk_track_where(const walk_track *t, uint32_t window_at, uint32_t samples, int *from, int *to) {
    *from = 0;
    *to = (int)samples - 8192; /* a start signal is seen with what follows it */
    if (!t->sure || t->misses >= WALK_WIDE) return; /* the goggles' call looks a little like a burst: the better one of a window counts */
    const int at = walk_diff(expected(t, walk_add(window_at, WALK_BEFORE)), window_at);
    if (at - WALK_REACH > *from) *from = at - WALK_REACH;
    if (at + WALK_REACH < *to) *to = at + WALK_REACH;
}

/* The windows from here on: by the last start signal, one period on */
static void follow(walk_track *t) {
    t->plan.id++;
    t->plan.at = walk_add(t->last, WALK_STREAM_WRAP + (uint32_t)(t->period / 256) - (uint32_t)WALK_BEFORE);
    t->plan.period = (uint32_t)t->period / 256u;
    t->plan.period_256 = (uint32_t)t->period % 256u;
}

void walk_track_pick(walk_track *t, uint32_t pick) {
    t->plan.pick = pick;
    if (t->known) follow(t);
    else t->plan.id++; /* it searches, from now on */
}

int walk_track_window(walk_track *t, uint32_t window_at, uint32_t samples, int start) {
    (void)samples;
    if (start < 0) {
        if (!t->known) return 0;
        t->hits = 0u;
        if (++t->misses < WALK_MISSES) return 0;
        search(t);
        return 1;
    }
    const uint32_t at = walk_add(window_at, (uint32_t)start);
    if (!t->known || abs(walk_diff(at, expected(t, at))) > WALK_REACH) {
        t->period = WALK_PERIOD_256;
        t->known = 1;
        t->sure = 0;
        t->hits = 1u;
        t->misses = 0u;
        t->last = at;
        follow(t);
        return 1;
    }
    /* how far it is from where the last one and the period have it; a start is found to 64 samples */
    const uint32_t want = expected(t, at);
    const int32_t off = walk_diff(at, want), since = walk_diff(at, t->last);
    if (since > 0 && t->hits + 1u >= WALK_SURE) {
        t->period += off * 256 / 8 / (int32_t)((since + WALK_PERIOD_256 / 512) / (WALK_PERIOD_256 / 256) + 1);
        if (t->period > WALK_PERIOD_256 + WALK_PERIOD_SPAN) t->period = WALK_PERIOD_256 + WALK_PERIOD_SPAN;
        if (t->period < WALK_PERIOD_256 - WALK_PERIOD_SPAN) t->period = WALK_PERIOD_256 - WALK_PERIOD_SPAN;
    }
    t->last = t->hits ? walk_add(want, (uint32_t)((int32_t)WALK_STREAM_WRAP + off / 2)) : at;
    if (++t->hits >= WALK_SURE) t->sure = 1;
    t->misses = 0u;
    if (start > WALK_BEFORE - WALK_SHIFT_MIN && start < WALK_BEFORE + WALK_SHIFT_MIN) return 0;
    follow(t);
    return 1;
}
