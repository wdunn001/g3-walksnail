/*
 * walk_feed.c — windows from the radio to whoever uses them (walk_feed.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "walk_feed.h"

#include <errno.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "walk_bridge.h"

#ifdef WALK_TRANSFER_FUZZ_COUNTERS
extern walk_transfer_fuzz_hit g_fuzz_hit;
#define FEED_HIT(F) (g_fuzz_hit.F++)
#else
#define FEED_HIT(F) ((void)0)
#endif

#define QUIET_MS    30      /* nothing came for so long: what an earlier user left behind is gone */
#define CLEAN_MS    500
#define ANSWER_MS   500     /* the radio looks at timer and ring for 16 ms first */
#define END_MS      500

struct walk_feed {
    walk_port       port;
    walk_parser     parser;
    pthread_t       thread;
    pthread_mutex_t lock;
    pthread_cond_t  some;
    int             running, ending, over;
    unsigned        n;                    /* windows in all: those that may wait, one being filled and one being used */
    walk_window    *w, **idle, **full;
    unsigned        idles, first, fulls;
    walk_window    *now;                  /* being filled */
    uint32_t        dropped, skipped, most;
    walk_parser     said;                 /* a copy for others */
};

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static int say(walk_feed *f, uint32_t op, const walk_plan *plan) {
    uint32_t m[4 + sizeof *plan / 4u] = { FPVS_MAGIC, FPVS_CMD_STREAM, op, plan ? (uint32_t)sizeof *plan : 0u };
    if (plan) memcpy(m + 4, plan, sizeof *plan);
    return f->port.write(f->port.ctx, m, 16u + (plan ? sizeof *plan : 0u));
}

static void *reader(void *arg) {
    walk_feed *f = arg;
    int64_t end = 0;
    for (;;) {
        const uint8_t *data;
        const int n = f->port.read(f->port.ctx, &data, 20);
        const int whole = n > 0 && walk_parse(&f->parser, f->now, data, (size_t)n);
        pthread_mutex_lock(&f->lock);
        if (whole) {
            const uint32_t skipped = f->now->head.w[WALK_H_SKIPPED];
            if (skipped > f->skipped) f->skipped = skipped;
            if (f->idles) {
                FEED_HIT(feed_whole);
                f->full[(f->first + f->fulls++) % f->n] = f->now;
                if (f->fulls > f->most) f->most = f->fulls;
                f->now = f->idle[--f->idles];
                pthread_cond_signal(&f->some);
            } else {
                FEED_HIT(feed_dropped);
                f->dropped++; /* the next one goes where this one was */
            }
        }
        f->said = f->parser;
        if (f->ending && !end) end = mono_ms() + END_MS;
        const int over = n < 0 || f->parser.ended || (end && mono_ms() > end);
        if (over) {
            f->over = 1;
            FEED_HIT(feed_reader_end);
            pthread_cond_broadcast(&f->some);
        }
        pthread_mutex_unlock(&f->lock);
        if (over) return NULL;
    }
}

static void take_down(walk_feed *f) {
    f->port.close(f->port.ctx);
    for (unsigned i = 0; f->w && i < f->n; i++) free(f->w[i].data);
    free(f->w);
    free(f->idle);
    free(f->full);
    pthread_mutex_destroy(&f->lock);
    pthread_cond_destroy(&f->some);
    free(f);
}

static int begin(walk_feed *f, const walk_plan *plan, uint32_t *status) {
    const uint8_t *data;
    /* An earlier user may have died with the stream running */
    if (say(f, WALK_OP_STOP, NULL) != 0) {
        FEED_HIT(feed_begin_fail);
        return -1;
    }
    const int64_t clean = mono_ms() + CLEAN_MS;
    for (int64_t quiet = mono_ms() + QUIET_MS; mono_ms() < quiet;) {
        const int n = f->port.read(f->port.ctx, &data, QUIET_MS);
        if (n < 0 || mono_ms() > clean) {
            FEED_HIT(feed_begin_fail);
            return -1;
        }
        if (n > 0) quiet = mono_ms() + QUIET_MS;
    }
    if (say(f, WALK_OP_START, plan) != 0) {
        FEED_HIT(feed_begin_fail);
        return -1;
    }
    for (const int64_t end = mono_ms() + ANSWER_MS; mono_ms() < end;) {
        const int n = f->port.read(f->port.ctx, &data, 20);
        if (n < 0) {
            FEED_HIT(feed_begin_fail);
            return -1;
        }
        if (n > 0) (void)walk_parse(&f->parser, f->now, data, (size_t)n);
        if (!f->parser.ended) continue;
        f->parser.ended = 0; /* this one was the beginning */
        *status = f->parser.status;
        if (f->parser.status) FEED_HIT(feed_begin_fail);
        else FEED_HIT(feed_begin_ok);
        return f->parser.status ? -1 : 0;
    }
    FEED_HIT(feed_begin_fail);
    return -1;
}

walk_feed *walk_feed_open(const walk_port *port, const walk_plan *plan, unsigned keep, uint32_t *status) {
    walk_feed *f = calloc(1, sizeof *f);
    uint32_t none;
    if (!status) status = &none;
    *status = 0u;
    if (!f) {
        port->close(port->ctx);
        return NULL;
    }
    f->port = *port;
    f->n = keep + 2u;
    pthread_mutex_init(&f->lock, NULL);
    pthread_cond_init(&f->some, NULL);
    f->w = calloc(f->n, sizeof *f->w);
    f->idle = calloc(f->n, sizeof *f->idle);
    f->full = calloc(f->n, sizeof *f->full);
    int ok = walk_plan_ok(plan) && f->w && f->idle && f->full;
    /* a window has the most room any plan of this format needs */
    const size_t room = ok ? (size_t)WALK_WINDOW_SAMPLES * walk_sample_bytes(plan->format) + WALK_BLOCKS_MAX : 0u;
    for (unsigned i = 0; ok && i < f->n; i++) {
        f->w[i].data = malloc(room);
        f->w[i].room = room;
        ok = f->w[i].data != NULL;
        if (ok) f->idle[f->idles++] = &f->w[i];
    }
    if (ok) {
        f->now = f->idle[--f->idles];
        ok = begin(f, plan, status) == 0 && pthread_create(&f->thread, NULL, reader, f) == 0;
    }
    if (!ok) {
        take_down(f);
        return NULL;
    }
    f->running = 1;
    return f;
}

walk_window *walk_feed_next(walk_feed *f, int ms) {
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_sec += ms / 1000;
    t.tv_nsec += ms % 1000 * 1000000L;
    if (t.tv_nsec >= 1000000000L) t.tv_sec++, t.tv_nsec -= 1000000000L;
    walk_window *w = NULL;
    pthread_mutex_lock(&f->lock);
    while (!f->fulls && !f->over)
        if (pthread_cond_timedwait(&f->some, &f->lock, &t) == ETIMEDOUT) break;
    if (f->fulls) {
        w = f->full[f->first];
        f->first = (f->first + 1u) % f->n;
        f->fulls--;
    }
    pthread_mutex_unlock(&f->lock);
    return w;
}

void walk_feed_done(walk_feed *f, walk_window *w) {
    pthread_mutex_lock(&f->lock);
    f->idle[f->idles++] = w;
    pthread_mutex_unlock(&f->lock);
}

int walk_feed_plan(walk_feed *f, const walk_plan *plan) { return walk_plan_ok(plan) ? say(f, WALK_OP_PLAN, plan) : -1; }

void walk_feed_stats_get(walk_feed *f, walk_feed_stats *s) {
    pthread_mutex_lock(&f->lock);
    *s = (walk_feed_stats){ .windows = f->said.windows, .lost = f->said.lost, .broken = f->said.broken, .cut = f->said.cut, .dropped = f->dropped,
                            .skipped = f->skipped, .most = f->most, .status = f->said.status, .ended = f->over && !f->fulls };
    pthread_mutex_unlock(&f->lock);
}

void walk_feed_stop(walk_feed *f) {
    if (!f->running) return;
    pthread_mutex_lock(&f->lock);
    f->ending = 1;
    const int over = f->over;
    pthread_mutex_unlock(&f->lock);
    if (!over) (void)say(f, WALK_OP_STOP, NULL);
    pthread_join(f->thread, NULL);
    f->running = 0;
}

void walk_feed_close(walk_feed *f) {
    walk_feed_stop(f);
    take_down(f);
}
