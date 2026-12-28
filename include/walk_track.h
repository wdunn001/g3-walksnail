/*
 * walk_track.h — where the next burst comes: from the start signals that were found to the plan of the AP's windows.
 *
 * A burst with its start signal has 119,296 samples and comes every 7163.055 us, which are 160,452.4; whoever calls the video
 * transmitter sets that pace, by a clock of its own. A window has 31 chunks: 5,120 samples before the burst and 2,560 behind it.
 * While nothing is known, windows come later by a quarter period each time, so that two in a row show any place.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_TRACK_H
#define WALK_TRACK_H

#include "walk_stream.h"

#define WALK_BURST          119296u
#define WALK_BURST_CHUNKS   31u
#define WALK_BEFORE         WALK_BEFORE_START
#define WALK_PERIOD_256     41075823   /* 7163.055 us in 256ths of a sample */
#define WALK_PERIOD_SPAN    16430      /* it is taken to be right to 400 ppm */
#define WALK_REACH          2560       /* samples either side in which a start is looked for, once a place is known */
#define WALK_SHIFT_MIN      384        /* the plan is changed when a burst lies so far from its place */
#define WALK_MISSES         42u        /* 0.3 s without a burst: look everywhere again */
#define WALK_WIDE           4u         /* and after so many: everywhere in the window */
#define WALK_SURE           3u         /* bursts in a row in their place: locked */

typedef struct {
    walk_plan plan;            /* what the AP is to do; plan.id rises with each change */
    int       known;           /* there is a place to look at */
    int       sure;            /* and bursts came there: locked, until WALK_MISSES or one elsewhere */
    uint32_t  hits, misses;    /* in a row */
    int32_t   period;          /* 256ths of a sample */
    uint32_t  last;            /* number of the last start signal's first sample */
    uint32_t  searches;        /* how often it began to look everywhere */
} walk_track;

void walk_track_init(walk_track *t, uint32_t format, uint32_t pick);

/* Where in a window to look for a start signal: from *from to before *to */
void walk_track_where(const walk_track *t, uint32_t window_at, uint32_t samples, int *from, int *to);

/* What came of it: `start` is the place in the window, or -1. Returns 1 if t->plan has changed. */
int walk_track_window(walk_track *t, uint32_t window_at, uint32_t samples, int start);

static inline int walk_track_locked(const walk_track *t) { return t->sure; }

/* Other antennas, or a DSP: a new plan, whose place is a new one too. An old one may be over for more than half of the timer's 1024 ms, and would be waited for */
void walk_track_pick(walk_track *t, uint32_t pick);

#endif /* WALK_TRACK_H */
