/*
 * hevc_fuzz.h: coverage counters for deterministic fuzz of avatar_stream.c and walk_pipeline.c (ASan/UBSan builds only).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef HEVC_FUZZ_H
#define HEVC_FUZZ_H

#ifdef HEVC_FUZZ_COUNTERS
typedef struct {
    unsigned room_overflow;
    unsigned skip_sync;
    unsigned push_short_nal;
    unsigned pre_start;
    unsigned sei_picture_end;
    unsigned sei_complete;
    unsigned sei_need_more;
    unsigned slice_boundary;
    unsigned slice_irap;
    unsigned param_boundary;
    unsigned param_set;
    unsigned unit_open;
    unsigned unit_drop;
    unsigned unit_hurt;
    unsigned video_lost;
    unsigned video_flush;
    unsigned osd_overrun;
    unsigned osd_bad;
    unsigned osd_whole;
    unsigned osd_dp_show;
    unsigned msg_bad;
    unsigned msg_ok;
    unsigned msg_osd_embed;
    unsigned given_up;
    unsigned incomplete;
    unsigned part_lost;
    unsigned block_unread;
    unsigned resync;
    unsigned repeat;
} avatar_stream_fuzz_hit;

typedef struct {
    unsigned video_open;
    unsigned size_change_fail;
    unsigned drop_idle;
    unsigned drop_submit_fail;
    unsigned submit_ok;
    unsigned pace_sleep;
    unsigned osd_hook;
    unsigned telem_hook;
} walk_pipeline_fuzz_hit;

void avatar_stream_fuzz_hit_reset(void);
void walk_pipeline_fuzz_hit_reset(void);
const avatar_stream_fuzz_hit *avatar_stream_fuzz_hits(void);
const walk_pipeline_fuzz_hit *walk_pipeline_fuzz_hits(void);
#else
typedef struct {
    unsigned _unused;
} avatar_stream_fuzz_hit;
typedef struct {
    unsigned _unused;
} walk_pipeline_fuzz_hit;

static inline void avatar_stream_fuzz_hit_reset(void) {}
static inline void walk_pipeline_fuzz_hit_reset(void) {}
static inline const avatar_stream_fuzz_hit *avatar_stream_fuzz_hits(void) { return NULL; }
static inline const walk_pipeline_fuzz_hit *walk_pipeline_fuzz_hits(void) { return NULL; }
#endif

#endif /* HEVC_FUZZ_H */