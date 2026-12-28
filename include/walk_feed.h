/*
 * walk_feed.h — windows from the radio (walk_stream.h) to whoever uses them: one thread reads USB and puts windows together, so
 * that a decoder which takes its time does not hold up the bus. When all windows are in use, whole ones are dropped and counted.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_FEED_H
#define WALK_FEED_H

#include <stddef.h>
#include <stdint.h>

#include "walk_link.h"

/* The two bulk endpoints. s2_bridge_port() is the radio's; tests have their own. */
typedef struct walk_port {
    void *ctx;
    /* The next transfer that ended, good until the next call. Returns its length, 0 if none came within ms, -1: no more will */
    int  (*read)(void *ctx, const uint8_t **data, int ms);
    /* 0: gone out. May be called while another thread is in read() */
    int  (*write)(void *ctx, const void *data, size_t n);
    void (*close)(void *ctx);
} walk_port;

typedef struct walk_feed walk_feed;

typedef struct {
    uint32_t windows, lost, broken, cut; /* walk_parser's */
    uint32_t dropped;                    /* whole ones for which there was no room */
    uint32_t skipped;                    /* left out by the radio, because it was too late for them */
    uint32_t most;                       /* that waited at once */
    uint32_t status;                     /* of the radio's answer, if it refused */
    int      ended;                      /* nothing more comes */
} walk_feed_stats;

/* Takes the port, also when it fails. `keep`: windows that may wait; each needs up to 1 MiB. NULL: the radio does not stream; *status
 * says why, 0: no answer */
walk_feed *walk_feed_open(const walk_port *port, const walk_plan *plan, unsigned keep, uint32_t *status);
/* The oldest window, or NULL if none came within ms. It is the caller's until walk_feed_done(). */
walk_window *walk_feed_next(walk_feed *f, int ms);
void walk_feed_done(walk_feed *f, walk_window *w);
/* Another plan for the radio. Nonzero: it did not go out */
int  walk_feed_plan(walk_feed *f, const walk_plan *plan);
void walk_feed_stats_get(walk_feed *f, walk_feed_stats *s);
/* Tells the radio to stop and waits until it has. Windows that came until then can still be taken. */
void walk_feed_stop(walk_feed *f);
void walk_feed_close(walk_feed *f);

#endif /* WALK_FEED_H */
