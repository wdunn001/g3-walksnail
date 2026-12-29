/*
 * walk_link.h — from USB transfers (or a recording) to a receiver: windows put together, samples unpacked, bursts followed.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_LINK_H
#define WALK_LINK_H

#include <stddef.h>
#include <stdint.h>

#include "avatar_fx.h"
#include "walk_receiver.h"
#include "walk_stream.h"
#include "walk_track.h"

#define WALK_WINDOW_SAMPLES (WALK_CHUNKS_MAX * WALK_CHUNK)
#define WALK_WINDOW_BYTES   (8u * WALK_WINDOW_SAMPLES + WALK_BLOCKS_MAX)

/* A window as it came */
typedef struct {
    walk_rec head, tail;
    uint8_t *data;
    size_t   room;       /* bytes there: WALK_WINDOW_BYTES are always enough */
    size_t   bytes;      /* samples, and behind them */
    size_t   blocks;     /* so many of the DSP's blocks, each with its record */
    uint32_t chunks;     /* whole ones that can be used, from the first on */
} walk_window;

/* ---- transfers to windows ---- */

typedef struct {
    int      open;       /* a header came */
    int      begun;
    uint32_t last_at, last_seq, turns;
    int      ended;      /* the AP's answer to STOP, or its own end */
    uint32_t status;     /* that came with it */
    uint32_t windows, lost, broken, cut; /* whole ones; missing by their numbers; whose bytes do not add up; with chunks written over */
} walk_parser;

/* One USB transfer into w. Returns 1 when that completes the window: it is then to be taken before the next call. */
int walk_parse(walk_parser *p, walk_window *w, const uint8_t *data, size_t n);

#ifdef WALK_TRANSFER_FUZZ_COUNTERS
typedef struct {
    unsigned parse_stream_end;
    unsigned parse_body_no_open;
    unsigned parse_overflow;
    unsigned parse_bad_over;
    unsigned parse_body;
    unsigned parse_partial;
    unsigned parse_tail;
    unsigned parse_block;
    unsigned parse_bad_rec;
    unsigned parse_head;
    unsigned complete_broken;
    unsigned complete_lost;
    unsigned complete_turns;
    unsigned complete_cut;
    unsigned complete_ok;
    unsigned block_next_ok;
    unsigned block_next_fail;
    unsigned link_window;
    unsigned link_dsp_only;
    unsigned link_unpack;
    unsigned link_push_iq;
    unsigned link_dsp_try;
    unsigned link_dsp_switch;
    unsigned feed_begin_ok;
    unsigned feed_begin_fail;
    unsigned feed_whole;
    unsigned feed_dropped;
    unsigned feed_reader_end;
} walk_transfer_fuzz_hit;

void walk_transfer_fuzz_hit_reset(void);
const walk_transfer_fuzz_hit *walk_transfer_fuzz_hits(void);
#else
typedef struct { unsigned _unused; } walk_transfer_fuzz_hit;

static inline void walk_transfer_fuzz_hit_reset(void) {}
static inline const walk_transfer_fuzz_hit *walk_transfer_fuzz_hits(void) { return NULL; }
#endif

/* ---- windows to a receiver ---- */

typedef struct {
    walk_track track;
    int        follow;       /* 0: windows lie as they lie, all of each is searched */
    const walk_receiver_ops *ops;
    void      *rx;
    avatar_ci16 *x[4];
    uint32_t   seq;
    uint32_t   windows, bursts;
    int        metric;       /* of the last start signal, 32768: no noise */
    int        start;        /* and its place in the window, -1: none */
    int        use_dsp;      /* 1: once the receiver knows how the signal is made, the DSP decodes it, and no samples come */
    int        dsp_state;    /* WALK_DSP_IS_*, as the radio last said */
    unsigned   dsp_bad;      /* windows in a row without a right word from it */
    uint32_t   dsp_windows, dsp_words, dsp_right, dsp_flags; /* flags: of all blocks, WALK_B_* */
    int        dsp_behind;   /* samples from a burst's end to its last block, the most so far */
} walk_link;

/* ops NULL: nothing is received, only bursts looked for */
int  walk_link_open(walk_link *l, uint32_t format, uint32_t pick, const walk_receiver_ops *ops, const walk_sink *sink);
/* Returns 1 if the AP is to have l->track.plan */
int  walk_link_window(walk_link *l, const walk_window *w);
void walk_link_close(walk_link *l);

/* The DSP's block at *at, counted in bytes behind the samples: its record and where its words begin; *at goes on. NULL: no more */
const uint8_t *walk_block_next(const walk_window *w, size_t *at, walk_rec *rec);

#define WALK_DSP_PATIENCE   8u  /* windows without a right word: samples again, the signal may be made in another way now */

/* The samples of the antenna in place `slot`, on the scale of 12 bits */
void walk_unpack(const walk_window *w, uint32_t slot, avatar_ci16 *out);
/* The best start signal of a window from `from` to before `to`, or -1 */
int walk_find_start(const avatar_ci16 *const *x, int ants, int n, int from, int to, int *metric);

/* The window's first sample since the timer's 0 before the first window, never starting again */
static inline uint64_t walk_window_sample(const walk_window *w) {
    return (uint64_t)w->head.w[WALK_H_TURNS] * WALK_STREAM_WRAP + w->head.w[WALK_H_AT];
}

#endif /* WALK_LINK_H */
