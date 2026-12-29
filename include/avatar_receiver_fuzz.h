/*
 * avatar_receiver_fuzz.h: coverage counters for deterministic fuzz of walk_receiver_radio() (ASan/UBSan builds only).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_RECEIVER_FUZZ_H
#define AVATAR_RECEIVER_FUZZ_H

#ifdef AVATAR_RECEIVER_FUZZ_COUNTERS
typedef struct {
    unsigned iq_bad;
    unsigned gap_restart;
    unsigned iq_late_whole;
    unsigned iq_late_part;
    unsigned iq_room;
    unsigned iq_gap_zero;
    unsigned work_no_find;
    unsigned work_wait;
    unsigned work_fail;
    unsigned work_ok;
    unsigned drop_quiet;
    unsigned tell_snr;
    unsigned tell_dsp;
    unsigned dsp_type;
    unsigned dsp_short;
    unsigned dsp_magic;
    unsigned dsp_bytes;
    unsigned dsp_len;
    unsigned dsp_block;
    unsigned dsp_ok;
    unsigned dsp_burst;
    unsigned dsp_part;
    unsigned flush_path;
    unsigned dsp_how;
} avatar_receiver_fuzz_hit;

void avatar_receiver_fuzz_hit_reset(void);
const avatar_receiver_fuzz_hit *avatar_receiver_fuzz_hits(void);
#else
typedef struct {
    unsigned _unused;
} avatar_receiver_fuzz_hit;

static inline void avatar_receiver_fuzz_hit_reset(void) {}
static inline const avatar_receiver_fuzz_hit *avatar_receiver_fuzz_hits(void) { return NULL; }
#endif

#endif /* AVATAR_RECEIVER_FUZZ_H */