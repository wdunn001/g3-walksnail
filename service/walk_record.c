/*
 * walk_record.c — windows from the radio to a file, and back (walk_record.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "walk_record.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FLUSH_BYTES (8u << 20) /* the kernel is to begin writing early, not all at once when its memory is full */
#define DEAF_MS     3000

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static int put(FILE *to, const void *p, size_t n) {
    errno = 0;
    return fwrite(p, 1, n, to) == n ? 0 : errno ? errno : EIO;
}

int walk_record(const walk_port *port, const walk_record_how *how, FILE *to, FILE *say, const volatile int *stop, walk_record_result *r) {
    memset(r, 0, sizeof *r);
    walk_link look;
    if (walk_link_open(&look, how->format, how->pick, NULL, NULL) != 0) {
        port->close(port->ctx);
        r->failed = ENOMEM;
        return -1;
    }
    walk_plan plan = look.track.plan;
    if (!how->follow) {
        plan.chunks = WALK_CHUNKS_MAX;
        plan.period = WALK_CHUNKS_MAX * WALK_CHUNK;
        look.follow = 0;
    }
    walk_rec head = { { WALK_FILE_MAGIC, WALK_FILE_VERSION, WALK_STREAM_HZ, how->khz, how->format | how->pick << 8, (uint32_t)how->gain_db, how->follow != 0, WALK_CHUNK } };
    walk_rec_seal(&head);
    r->failed = put(to, &head, sizeof head);
    r->bytes = sizeof head;
    uint32_t status = 0u;
    walk_feed *feed = r->failed ? port->close(port->ctx), NULL : walk_feed_open(port, &plan, how->keep, &status);
    if (!feed) {
        r->feed.status = status;
        if (!r->failed) r->failed = -1;
        walk_link_close(&look);
        return -1;
    }
    uint64_t flushed = 0u;
    int64_t told = mono_ms(), heard = told;
    int stopping = 0;
    while (!r->failed) {
        if (!stopping && ((stop && *stop) || (how->windows && r->windows >= how->windows))) {
            walk_feed_stats_get(feed, &r->feed); /* now: the window that STOP cuts short is no fault */
            walk_feed_stop(feed); /* what waits is still written */
            stopping = 1;
        }
        walk_window *w = walk_feed_next(feed, 50);
        if (w) {
            heard = mono_ms();
            const size_t n = (size_t)w->tail.w[WALK_T_SENT] * WALK_CHUNK * walk_sample_bytes(w->head.w[WALK_H_FORMAT] & 0xffu);
            const int more = !how->windows || r->windows < how->windows;
            if (more) {
                r->failed = put(to, &w->head, sizeof w->head);
                if (!r->failed) r->failed = put(to, &w->tail, sizeof w->tail);
                if (!r->failed) r->failed = put(to, w->data, n);
                r->bytes += 2u * WALK_REC_BYTES + n;
                r->windows++;
                /* Looking for bursts takes time the disk may need: not in all windows if they need not be followed */
                if (how->follow || r->windows % 16u == 1u) {
                    if (walk_link_window(&look, w) && !stopping) (void)walk_feed_plan(feed, &look.track.plan);
                    r->bursts = look.bursts;
                }
            }
            walk_feed_done(feed, w);
#ifdef __linux__
            if (r->bytes - flushed >= FLUSH_BYTES && fflush(to) == 0) {
                (void)sync_file_range(fileno(to), (off_t)flushed, (off_t)(r->bytes - flushed), SYNC_FILE_RANGE_WRITE);
                flushed = r->bytes;
            }
#endif
        } else {
            walk_feed_stats s;
            walk_feed_stats_get(feed, &s);
            if (s.ended) {
                if (!stopping && !(how->windows && r->windows >= how->windows)) r->failed = -1;
                break;
            }
            if (!stopping && mono_ms() - heard > DEAF_MS) r->failed = -1;
        }
        if (say && mono_ms() - told >= 1000) {
            walk_feed_stats s;
            walk_feed_stats_get(feed, &s);
            told = mono_ms();
            fprintf(say, "record: %u windows, %.1f MB, bursts in %u of %u looked at, %u waiting at most, lost %u, dropped %u, cut %u, skipped %u\n", r->windows,
                    (double)r->bytes / 1e6, look.bursts, look.windows, s.most, s.lost, s.dropped, s.cut, s.skipped);
        }
    }
    if (!stopping) walk_feed_stats_get(feed, &r->feed);
    walk_feed_stop(feed);
    walk_feed_close(feed);
    walk_link_close(&look);
    if (fflush(to) != 0 && !r->failed) r->failed = errno ? errno : EIO;
    return r->failed ? -1 : 0;
}

int walk_file_head(FILE *f, walk_rec *head) {
    return fread(head, sizeof *head, 1, f) == 1 && walk_rec_ok(head, WALK_FILE_MAGIC) && head->w[1] == WALK_FILE_VERSION ? 0 : -1;
}

int walk_file_next(FILE *f, walk_window *w) {
    const size_t got = fread(&w->head, 1, sizeof w->head, f);
    if (got == 0) return 0;
    if (got != sizeof w->head || !walk_rec_ok(&w->head, WALK_HEAD_MAGIC) || (w->head.w[WALK_H_FORMAT] & 0xffu) >= WALK_F_COUNT) return -1;
    if (fread(&w->tail, sizeof w->tail, 1, f) != 1 || !walk_rec_ok(&w->tail, WALK_TAIL_MAGIC)) return -1;
    if (w->tail.w[WALK_T_SENT] > WALK_CHUNKS_MAX || w->tail.w[WALK_T_GOOD] > w->tail.w[WALK_T_SENT]) return -1;
    w->bytes = (size_t)w->tail.w[WALK_T_SENT] * WALK_CHUNK * walk_sample_bytes(w->head.w[WALK_H_FORMAT] & 0xffu);
    w->chunks = w->tail.w[WALK_T_GOOD];
    if (w->bytes > w->room) return -1;
    return fread(w->data, 1, w->bytes, f) == w->bytes ? 1 : -1;
}

/* ---- */

typedef struct { FILE *to; walk_decode_result *r; } video;
static void on_picture(void *ctx, const uint8_t *au, size_t n, int key) {
    const video *v = ctx;
    (void)key;
    v->r->pictures++;
    v->r->bytes += n;
    if (v->to) (void)fwrite(au, 1, n, v->to);
}

int walk_decode_file(FILE *f, FILE *hevc, walk_decode_result *r) {
    memset(r, 0, sizeof *r);
    video v = { hevc, r };
    const walk_sink sink = { .ctx = &v, .access_unit = on_picture };
    walk_rec head;
    walk_link link;
    walk_window w = { .room = WALK_WINDOW_BYTES, .data = malloc(WALK_WINDOW_BYTES) };
    if (!w.data || walk_file_head(f, &head) != 0 || (head.w[4] & 0xffu) >= WALK_F_COUNT || walk_link_open(&link, head.w[4] & 0xffu, head.w[4] >> 8, walk_receiver_radio(), &sink) != 0) {
        free(w.data);
        return -1;
    }
    link.follow = 0;
    int k;
    double all = 0;
    while ((k = walk_file_next(f, &w)) == 1) {
        struct timespec a, b;
        clock_gettime(CLOCK_MONOTONIC, &a);
        (void)walk_link_window(&link, &w);
        clock_gettime(CLOCK_MONOTONIC, &b);
        const double us = (double)(b.tv_sec - a.tv_sec) * 1e6 + (double)(b.tv_nsec - a.tv_nsec) / 1e3;
        all += us;
        if (us > r->most_us) r->most_us = us;
        r->over += us > 7163.0;
        r->windows++;
    }
    r->bursts = link.bursts;
    r->mean_us = r->windows ? all / r->windows : 0;
    walk_link_close(&link);
    free(w.data);
    return k;
}
