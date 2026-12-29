/*
 * avatar_stream.h: from the Walksnail Avatar's corrected blocks to pictures, OSD screens and what the VTX says of itself (docs/avatar/PROTOCOL.md, 10).
 *
 * Blocks go in as they come, right or not; out go HEVC access units in order. A block that is missing or incomplete is waited for, since the VTX may send it
 * again, and then given up.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_STREAM_H
#define AVATAR_STREAM_H

#include <stddef.h>
#include <stdint.h>

#include "walk_receiver.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    AVATAR_PART = 288, AVATAR_PART_HEAD = 8, AVATAR_PART_BYTES = AVATAR_PART - AVATAR_PART_HEAD, /* a sub-record: two code words */
    AVATAR_PARTS_MAX = 24, AVATAR_PAYLOAD_MAX = AVATAR_PARTS_MAX * AVATAR_PART_BYTES,
    AVATAR_SLOTS = 64,                /* blocks held at most: a power of 2 */
    AVATAR_WAIT = 12,                 /* blocks to wait for one that is missing: three bursts */
    AVATAR_GAP = 30,                  /* bursts: 120 blocks of the 256 that have different numbers */
    AVATAR_MSP_MAX = 4096
};

/* ---- the HEVC stream ---- */
typedef struct {
    walk_sink sink;
    uint8_t  *buf;                    /* the access unit so far */
    size_t    len, room;
    size_t    nal;                    /* where the last NAL unit's start code is in it */
    int       head;                   /* that start code's length, 0: no NAL unit yet */
    int       known;                  /* it was looked at: what it is */
    unsigned  zeros;
    int       last;                   /* slices: the last one's place, by the first 8 bits of its address. -1: none */
    int       picture, key, hurt, sets; /* of this access unit */
    int       skip;                   /* something is missing: nothing counts until the next start code */
    int       open;                   /* a whole key picture has gone out */
    uint32_t  units, units_hurt, units_dropped;
} avatar_video;
int  avatar_video_init(avatar_video *v, const walk_sink *sink); /* -1: no memory */
void avatar_video_free(avatar_video *v);
void avatar_video_push(avatar_video *v, const uint8_t *p, size_t n);
void avatar_video_lost(avatar_video *v);  /* bytes are missing here */
void avatar_video_flush(avatar_video *v); /* no more comes: what is there goes out */

/* ---- the OSD: an MSP stream in pieces ---- */
typedef struct {
    walk_osd_screen screen, next;     /* shown; being drawn (MSP version 1) */
    uint8_t  buf[AVATAR_MSP_MAX + 9];
    size_t   len;
    int      cols, rows;              /* of version 1's canvas */
    uint32_t screens, bad;
} avatar_osd;
void avatar_osd_init(avatar_osd *o);
int  avatar_osd_push(avatar_osd *o, const uint8_t *p, size_t n); /* how many whole screens came */

/* ---- all of it ---- */
typedef struct {
    int      state;                   /* 2: it heard a searching goggle, 3: linked, 0: not said */
    uint32_t goggles, vtx;
    int      width, height, fps;      /* 0: not said */
    uint32_t video_count;             /* the format message's counter */
    int      armed, standby;          /* -1: not said */
    int32_t  battery_mv, temperature; /* temperature: 1/10 degree C */
    uint32_t up_khz, down_khz;
    uint32_t messages, bad;           /* with a right sum, and not */
} avatar_said;

typedef struct {
    uint8_t  full;                    /* 1: something is there */
    uint8_t  words_n;
    uint64_t good;                    /* as avatar_block's */
    uint16_t user, video;
    uint8_t  data[AVATAR_PARTS_MAX * AVATAR_PART];
} avatar_slot;

typedef struct {
    walk_sink    sink;
    avatar_video video;
    avatar_osd   osd;
    avatar_said  said;
    avatar_slot  slot[AVATAR_SLOTS];
    int          wait;                /* AVATAR_WAIT; set another after init */
    int          running;             /* a block has come: `next` counts */
    uint8_t      next, newest;        /* sequence numbers: the next to go out; the highest seen */
    int          stuck;               /* blocks since `next` is waited for */
    int          strange, strange_at; /* numbers in a row that fit in nowhere */
    uint32_t     blocks, unread, repeats, given_up, incomplete, video_bytes, resyncs;
} avatar_stream;

int  avatar_stream_init(avatar_stream *s, const walk_sink *sink); /* -1: no memory */
void avatar_stream_free(avatar_stream *s);
/* A block's code words, 144 bytes each; bit w of `good`: word w is right. To be called for blocks nothing of which could be read, too. */
void avatar_stream_block(avatar_stream *s, const uint8_t *data, int words, uint64_t good);
/* The four blocks of a burst, in its order. Better than one by one: whether an empty block is new or only fills a place shows by its neighbours */
void avatar_stream_burst(avatar_stream *s, const uint8_t *const data[4], const int words[4], const uint64_t good[4]);
/* No burst was read for so long that blocks' numbers may have begun again (AVATAR_GAP): the next one counts as the first */
void avatar_stream_gap(avatar_stream *s);
void avatar_stream_flush(avatar_stream *s);

#ifdef __cplusplus
}
#endif
#endif
