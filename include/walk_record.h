/*
 * walk_record.h — windows from the radio to a file, and back. docs/walkiq.md describes the file; tools/walkiq.py reads it.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_RECORD_H
#define WALK_RECORD_H

#include <stdio.h>

#include "walk_feed.h"

#define WALK_FILE_MAGIC     0x46514957u /* "WIQF" */
#define WALK_FILE_VERSION   1u

typedef struct {
    uint32_t format, pick;  /* pick: with WALK_DSP_* << 8 the DSP decodes the bursts besides */
    int      follow;        /* only windows with bursts in them, once some were found; else all there is */
    uint32_t windows;       /* 0: until `stop` */
    uint32_t khz;           /* for the file's header */
    int32_t  gain_db;       /* the same; WALK_GAIN_AUTO: gain control */
    unsigned keep;          /* windows that may wait for the disk */
} walk_record_how;
#define WALK_GAIN_AUTO      1000

typedef struct {
    walk_feed_stats feed;
    uint32_t windows, bursts;
    uint64_t bytes;
    int      failed;        /* errno of the file, or -1: the radio did not stream or stopped */
} walk_record_result;

/* From the port to the file until `windows` or *stop. `say`: a line a second, or NULL. Returns 0 if all went well. */
int walk_record(const walk_port *port, const walk_record_how *how, FILE *to, FILE *say, const volatile int *stop, walk_record_result *r);

/* Reading one: walk_file_head() once, then windows until 0. -1: not such a file, or damaged */
int walk_file_head(FILE *f, walk_rec *head);
int walk_file_next(FILE *f, walk_window *w);

/* A recording through the same receiver as `join`, as fast as it goes. The time each window takes, on the machine it runs on: at
 * 7163 us and more it could not follow a transmitter. */
typedef struct {
    uint32_t windows, bursts, pictures, over; /* over: windows that took longer than a period */
    uint64_t bytes;                           /* of video */
    double   mean_us, most_us;
    uint32_t how;                             /* the last signal with right words, WALK_DSP_*; 0: none, or not for the DSP */
} walk_decode_result;
int walk_decode_file(FILE *f, FILE *hevc, walk_decode_result *r);

/* A recording whose windows have samples and the DSP's words of the same burst (`record --dsp`): the C receiver does each burst again, with one antenna, as the DSP is
 * told to, and the two are held against each other. `say`: a line for each burst, or NULL. Returns -1 if it cannot be read. */
typedef struct {
    uint32_t windows, bursts;    /* with a burst that both have found */
    uint32_t dsp_missed, c_missed; /* bursts that only the C receiver, or only the DSP found */
    uint32_t words, both, dsp_only, c_only; /* right in both; only in one of them */
    uint32_t no_turn;            /* of c_only: the DSP did not get to them */
    uint32_t different;          /* right in both by their checks, and yet not the same: that must never be */
    uint32_t lock_differs;       /* bursts whose start, carrier, scale or DC are not the same number */
    uint32_t passes, pairs;
    int      behind;             /* samples from a burst's end to its last block, at most */
    uint32_t cycles;             /* the AP's, for finding a burst and locking to it, at most */
    uint32_t flags;              /* WALK_B_*, of all blocks */
} walk_compare_result;
int walk_compare_file(FILE *f, FILE *say, walk_compare_result *r);

#endif /* WALK_RECORD_H */
