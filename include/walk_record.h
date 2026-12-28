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
    uint32_t format, pick;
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
} walk_decode_result;
int walk_decode_file(FILE *f, FILE *hevc, walk_decode_result *r);

#endif /* WALK_RECORD_H */
