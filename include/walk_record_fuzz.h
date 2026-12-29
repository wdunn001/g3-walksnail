/*
 * walk_record_fuzz.h: coverage counters for deterministic fuzz of walk_file_* and walk_decode_file() (ASan/UBSan builds only).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_RECORD_FUZZ_H
#define WALK_RECORD_FUZZ_H

#ifdef WALK_RECORD_FUZZ_COUNTERS
typedef struct {
    unsigned file_head_read_fail;
    unsigned file_head_bad;
    unsigned file_head_version;
    unsigned file_head_ok;
    unsigned file_next_eof;
    unsigned file_next_bad_head;
    unsigned file_next_bad_tail;
    unsigned file_next_bad_len;
    unsigned file_next_room;
    unsigned file_next_short_body;
    unsigned file_next_ok;
    unsigned decode_setup_fail;
    unsigned decode_window;
    unsigned decode_slow;
    unsigned decode_picture;
    unsigned decode_bursts;
    unsigned decode_dsp;
    unsigned decode_eof;
    unsigned decode_read_err;
} walk_record_fuzz_hit;

void walk_record_fuzz_hit_reset(void);
const walk_record_fuzz_hit *walk_record_fuzz_hits(void);
#else
typedef struct {
    unsigned _unused;
} walk_record_fuzz_hit;

static inline void walk_record_fuzz_hit_reset(void) {}
static inline const walk_record_fuzz_hit *walk_record_fuzz_hits(void) { return NULL; }
#endif

#endif /* WALK_RECORD_FUZZ_H */