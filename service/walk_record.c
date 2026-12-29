/*
 * walk_record.c — windows from the radio to a file, and back (walk_record.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "walk_record.h"
#include "walk_record_fuzz.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "avatar_dsp.h"
#include "avatar_rx.h"

#define FLUSH_BYTES (8u << 20) /* the kernel is to begin writing early, not all at once when its memory is full */
#define DEAF_MS     3000

#ifdef WALK_RECORD_FUZZ_COUNTERS
walk_record_fuzz_hit g_walk_record_fuzz_hit;

void walk_record_fuzz_hit_reset(void) { memset(&g_walk_record_fuzz_hit, 0, sizeof g_walk_record_fuzz_hit); }
const walk_record_fuzz_hit *walk_record_fuzz_hits(void) { return &g_walk_record_fuzz_hit; }
#define RHIT(F) (g_walk_record_fuzz_hit.F++)
#else
#define RHIT(F) ((void)0)
#endif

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
            const size_t n = w->bytes; /* with the DSP's blocks, if it had some */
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
    if (fread(head, sizeof *head, 1, f) != 1) {
        RHIT(file_head_read_fail);
        return -1;
    }
    if (!walk_rec_ok(head, WALK_FILE_MAGIC)) {
        RHIT(file_head_bad);
        return -1;
    }
    if (head->w[1] != WALK_FILE_VERSION) {
        RHIT(file_head_version);
        return -1;
    }
    RHIT(file_head_ok);
    return 0;
}

int walk_file_next(FILE *f, walk_window *w) {
    const size_t got = fread(&w->head, 1, sizeof w->head, f);
    if (got == 0) {
        RHIT(file_next_eof);
        return 0;
    }
    if (got != sizeof w->head || !walk_rec_ok(&w->head, WALK_HEAD_MAGIC) || (w->head.w[WALK_H_FORMAT] & 0xffu) >= WALK_F_COUNT) {
        RHIT(file_next_bad_head);
        return -1;
    }
    if (fread(&w->tail, sizeof w->tail, 1, f) != 1 || !walk_rec_ok(&w->tail, WALK_TAIL_MAGIC)) {
        RHIT(file_next_bad_tail);
        return -1;
    }
    if (w->tail.w[WALK_T_SENT] > WALK_CHUNKS_MAX || w->tail.w[WALK_T_GOOD] > w->tail.w[WALK_T_SENT]) {
        RHIT(file_next_bad_len);
        return -1;
    }
    w->blocks = w->tail.w[WALK_T_DSP] & 0xffffu;
    w->bytes = (size_t)w->tail.w[WALK_T_SENT] * WALK_CHUNK * walk_sample_bytes(w->head.w[WALK_H_FORMAT] & 0xffu) + w->blocks;
    w->chunks = w->tail.w[WALK_T_GOOD];
    if (w->bytes > w->room) {
        RHIT(file_next_room);
        return -1;
    }
    if (fread(w->data, 1, w->bytes, f) != w->bytes) {
        RHIT(file_next_short_body);
        return -1;
    }
    RHIT(file_next_ok);
    return 1;
}

/* ---- */

typedef struct { FILE *to; walk_decode_result *r; } video;
static void on_picture(void *ctx, const uint8_t *au, size_t n, int key) {
    const video *v = ctx;
    (void)key;
    RHIT(decode_picture);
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
    if (!w.data || walk_file_head(f, &head) != 0 || (head.w[4] & 0xffu) >= WALK_F_COUNT ||
        walk_link_open(&link, head.w[4] & 0xffu, head.w[4] >> 8 & 0xffu, walk_receiver_radio(), &sink) != 0) {
        RHIT(decode_setup_fail);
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
        if (us > 7163.0) RHIT(decode_slow);
        r->over += us > 7163.0;
        r->windows++;
        RHIT(decode_window);
    }
    r->bursts = link.bursts;
    if (r->bursts > 0) RHIT(decode_bursts);
    if (link.dsp_windows > 0) RHIT(decode_dsp);
    r->how = link.ops->dsp_how ? link.ops->dsp_how(link.rx) : 0u;
    r->mean_us = r->windows ? all / r->windows : 0;
    walk_link_close(&link);
    free(w.data);
    if (k == 0) RHIT(decode_eof);
    else RHIT(decode_read_err);
    return k;
}

int walk_compare_file(FILE *f, FILE *say, walk_compare_result *r) {
    memset(r, 0, sizeof *r);
    walk_rec head, b;
    walk_window w = { .room = WALK_WINDOW_BYTES, .data = malloc(WALK_WINDOW_BYTES) };
    avatar_ci16 *x = malloc(WALK_WINDOW_SAMPLES * sizeof *x);
    avatar_burst *c = malloc(sizeof *c);
    uint8_t *data = malloc(AVATAR_BLOCK_BYTES_MAX);
    int k = !w.data || !x || !c || !data || walk_file_head(f, &head) != 0 ? -1 : 0;
    if (!k) r->behind = INT32_MIN;
    while (!k && (k = walk_file_next(f, &w)) == 1) {
        const uint32_t word = w.head.w[WALK_H_FORMAT], format = word & 0xffu, dsp = word >> 16 & 0xffu, ants = walk_format_ants(format);
        uint32_t slot = 0;
        k = 0;
        r->windows++;
        if (!dsp || !w.chunks) continue;
        while (slot < ants && walk_format_ant(format, word >> 8 & 0xffu, slot) != walk_dsp_antenna(dsp)) slot++;
        if (slot == ants) continue; /* its samples were not recorded */
        const int n = (int)(w.chunks * WALK_CHUNK);
        const avatar_ci16 *const ant[1] = { x };
        avatar_found at;
        avatar_config cfg = avatar_config_usual(1);
        cfg.again = 0, cfg.limit = 127, cfg.ports = dsp & WALK_DSP_TWO ? 2 : 1, cfg.mod = AVATAR_QPSK + (int)(dsp & WALK_DSP_MOD) - 1;
        walk_unpack(&w, slot, x);
        const int found = avatar_find(ant, 1, n, WALK_BEFORE_START - 1024, WALK_BEFORE_START + 1024, &at) && avatar_receive(c, &cfg, ant, n, &at) >= 0;
        size_t place = 0;
        uint32_t blocks = 0, both = 0, dsp_only = 0, c_only = 0, no_turn = 0, different = 0, passes = 0, lock = 0;
        for (const uint8_t *p; (p = walk_block_next(&w, &place, &b)) != NULL; blocks++) {
            const int pairs = (int)(walk_dsp_bytes(dsp) / AVATAR_DSP_PAIR);
            const avatar_block *o = &c->block[b.w[WALK_B_WHAT] & 3u];
            const uint64_t good = avatar_dsp_block(p, pairs, b.w[WALK_B_GOOD] | (uint64_t)b.w[WALK_B_GOOD_2] << 32, data);
            passes += b.w[WALK_B_PASSES];
            r->pairs += (uint32_t)__builtin_popcount(b.w[WALK_B_DONE]);
            r->flags |= b.w[WALK_B_WHAT] >> 16;
            if (b.w[WALK_B_CYCLES] > r->cycles) r->cycles = b.w[WALK_B_CYCLES];
            if ((int)b.w[WALK_B_BEHIND] > r->behind) r->behind = (int)b.w[WALK_B_BEHIND];
            if (!found) continue;
            lock |= (int)b.w[WALK_B_AT] != at.at || (int)b.w[WALK_B_START] != c->lock.start || (int32_t)b.w[WALK_B_STEP] != c->lock.step || (int)b.w[WALK_B_UP] != c->lock.up ||
                    b.w[WALK_B_DC] != ((uint32_t)(uint16_t)c->lock.dc[0].i | (uint32_t)(uint16_t)c->lock.dc[0].q << 16);
            for (int i = 0; i < 2 * pairs; i++) {
                const int here = (int)(o->good >> i & 1u), there = (int)(good >> i & 1u);
                both += (uint32_t)(here && there), dsp_only += (uint32_t)(there && !here), c_only += (uint32_t)(here && !there);
                no_turn += (uint32_t)(here && !there && !(b.w[WALK_B_DONE] >> i % pairs & 1u));
                different += here && there && memcmp(data + i * AVATAR_WORD_BYTES, o->data + i * AVATAR_WORD_BYTES, AVATAR_WORD_BYTES) != 0;
            }
            r->words += (uint32_t)(2 * pairs);
        }
        r->bursts += found && blocks;
        r->dsp_missed += found && !blocks, r->c_missed += !found && blocks;
        r->both += both, r->dsp_only += dsp_only, r->c_only += c_only, r->no_turn += no_turn, r->different += different, r->passes += passes, r->lock_differs += lock;
        if (say && (found || blocks))
            fprintf(say, "compare: window %u: %u right in both, %u only by the DSP, %u only in C (%u had no turn), %u DIFFERENT; %s; %u passes, %d samples after the burst's end\n",
                    w.head.w[WALK_H_SEQ], both, dsp_only, c_only, no_turn, different, !blocks ? "the DSP has nothing" : !found ? "C found no burst" : lock ? "LOCK DIFFERS" : "the same lock", passes,
                    blocks ? (int)b.w[WALK_B_BEHIND] : 0);
    }
    free(w.data);
    free(x);
    free(c);
    free(data);
    return k;
}
