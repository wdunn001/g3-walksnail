/*
 * walk_stream.h — pieces of the radio's sample ring on their way to Linux: what the host asks for (walk_plan) and what
 * goes over USB. Shared by the AP firmware, the goggles' program and the tests; a recording is made of the same records.
 *
 * Time is counted in samples at 22.4 MS/s. The radio's 122.88 MHz timer starts again after 1024 ms, and so does the
 * number of a sample: 22,937,600 samples, which are 256 fills of the ring. 192 ticks are 35 samples.
 *
 * A window is a header record, its chunks of 4096 samples, what the radio's DSP made of the burst in it, if the plan says so, and a trailer record. Records have 64 bytes, chunks whole
 * kilobytes, so a USB transfer whose length leaves 64 when divided by 1024 ends with a record, and no other does.
 *
 * Nothing here sends anything on the air.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_STREAM_H
#define WALK_STREAM_H

#include <stdint.h>

#define WALK_STREAM_HZ      22400000u
#define WALK_STREAM_WRAP    22937600u   /* samples in the timer's 1024 ms */
#define WALK_TIMER_WRAP     125829120u  /* and its ticks */
#define WALK_RING_SAMPLES   89600u      /* 4 ms, 8 bytes a sample */
#define WALK_CHUNK          4096u       /* samples */
#define WALK_CHUNKS_MAX     32u
#define WALK_ALIGN          128u        /* a window begins at a multiple of so many samples in the ring: 1024 bytes */
#define WALK_REC_BYTES      64u
#define WALK_TICKS          192u
#define WALK_PER            35u

/* How samples come. The first and the last two need all four antennas in the ring at 8 bits, ONE16 antennas 0 and 1 at 16. */
enum walk_format {
    WALK_F_QUAD8 = 0,  /* 8 bytes a sample: I, Q of antennas 0 to 3, 8 bits each. As it lies in the ring: not copied */
    WALK_F_ONE16 = 1,  /* 4 bytes: I, Q of antenna `pick`, 0 or 1, 16 bits each (12 of them in use) */
    WALK_F_PAIR8 = 2,  /* 4 bytes: I, Q, I, Q of antennas 0 and 1 (pick 0) or 2 and 3 (pick 1), 8 bits each */
    WALK_F_ONE8  = 3,  /* 2 bytes: I, Q of antenna `pick`, 8 bits each */
    WALK_F_COUNT = 4,
};
/* An 8-bit value is a 12-bit one with its low four bits dropped */
#define WALK_SHIFT_8        4u

static inline uint32_t walk_sample_bytes(uint32_t format) {
    return format == WALK_F_QUAD8 ? 8u : format == WALK_F_ONE8 ? 2u : 4u;
}
static inline uint32_t walk_format_ants(uint32_t format) {
    return format == WALK_F_QUAD8 ? 4u : format == WALK_F_PAIR8 ? 2u : 1u;
}
/* The number of the antenna in place `slot` of a sample */
static inline uint32_t walk_format_ant(uint32_t format, uint32_t pick, uint32_t slot) {
    return format == WALK_F_QUAD8 ? slot : format == WALK_F_PAIR8 ? 2u * pick + slot : pick;
}

/* FPVS_CMD_STREAM: a0 is one of these, a1 the bytes that follow in the same transfer */
enum walk_stream_op {
    WALK_OP_START = 1,  /* a walk_plan follows. Answered; then windows come until STOP, `count` or an error */
    WALK_OP_PLAN  = 2,  /* while windows come: another plan, from the next window on. No answer: windows carry their plan's id */
    WALK_OP_STOP  = 3,  /* the stream ends with an answer like that to START */
};

/* Bits 8 to 15 of a plan's `pick`: the DSP is to decode the burst that begins WALK_BEFORE_START samples into the window, of one antenna. There is nothing here that
 * could be an address: where the DSP reads and writes is the AP firmware's own. */
#define WALK_BEFORE_START   5120
#define WALK_DSP_MOD        3u          /* 1 QPSK, 2 16QAM, 3 64QAM; 0: the DSP has nothing to do */
#define WALK_DSP_TWO        4u          /* two transmit ports */
#define WALK_DSP_OFF(ports) ((ports) << 3)  /* bit n: port n of the two sends nothing */
#define WALK_DSP_ANT(a)     ((a) << 5)
#define WALK_DSP_ONLY       0x80u       /* and no samples */
static inline uint32_t walk_plan_pick(uint32_t pick) { return pick & 0xffu; }
static inline uint32_t walk_plan_dsp(uint32_t pick) { return pick >> 8; }
static inline uint32_t walk_dsp_off(uint32_t dsp) { return dsp >> 3 & 3u; }
static inline uint32_t walk_dsp_antenna(uint32_t dsp) { return dsp >> 5 & 3u; }
static inline uint32_t walk_dsp_bytes(uint32_t dsp) { return 8u * (dsp & WALK_DSP_MOD) * 384u; } /* a block's pairs of code words */
static inline int walk_dsp_ok(uint32_t dsp, uint32_t format) {
    if (!dsp) return 1;
    return dsp <= 0xffu && (dsp & WALK_DSP_MOD) && (dsp & WALK_DSP_TWO ? walk_dsp_off(dsp) != 3u : !walk_dsp_off(dsp)) &&
           (format != WALK_F_ONE16 || walk_dsp_antenna(dsp) < 2u);
}

#define WALK_DSP_PERIOD     150000u     /* a plan with one has windows at least so far apart: a burst and its decoding */
#define WALK_AT_NOW         0xffffffffu /* plan.at: as soon as it can be */

typedef struct {
    uint32_t id;
    uint32_t format, pick; /* pick: the lowest 8 bits; above them WALK_DSP_*, so that the plan is no longer than it was */
    uint32_t at;          /* number of a window's first sample. If that is over: later ones, by whole periods */
    uint32_t period;      /* samples from one window's start to the next one's, */
    uint32_t period_256;  /* and 256ths of one */
    uint32_t chunks;      /* in a window */
    uint32_t count;       /* windows, 0: until STOP */
} walk_plan;

static inline int walk_plan_ok(const walk_plan *p) {
    static const uint8_t picks[WALK_F_COUNT] = { 1, 2, 2, 4 };
    return p->format < WALK_F_COUNT && walk_plan_pick(p->pick) < picks[p->format] && walk_dsp_ok(walk_plan_dsp(p->pick), p->format) && (p->at < WALK_STREAM_WRAP || p->at == WALK_AT_NOW) &&
           p->chunks >= 1u && p->chunks <= WALK_CHUNKS_MAX && p->period >= p->chunks * WALK_CHUNK &&
           p->period <= WALK_STREAM_WRAP / 8u && p->period_256 < 256u && (!walk_plan_dsp(p->pick) || p->period >= WALK_DSP_PERIOD);
}

/* ---- numbers of samples ---- */

static inline uint32_t walk_add(uint32_t at, uint32_t n) { return (at + n) % WALK_STREAM_WRAP; }

/* a - b, the shorter way round */
static inline int32_t walk_diff(uint32_t a, uint32_t b) {
    int32_t d = (int32_t)a - (int32_t)b;
    if (d >= (int32_t)(WALK_STREAM_WRAP / 2u)) d -= (int32_t)WALK_STREAM_WRAP;
    if (d < -(int32_t)(WALK_STREAM_WRAP / 2u)) d += (int32_t)WALK_STREAM_WRAP;
    return d;
}

/* The timer's register, 1 ms subframes in bits 20 to 29 and ticks of 122880 below, as a number of a sample */
static inline uint32_t walk_timer_sample(uint32_t reg) {
    const uint32_t t = ((reg >> 20) & 0x3ffu) * 122880u + (reg & 0xfffffu);
    return (t / WALK_TICKS * WALK_PER + t % WALK_TICKS * WALK_PER / WALK_TICKS) % WALK_STREAM_WRAP;
}

/* ---- records ---- */

#define WALK_HEAD_MAGIC     0x48514957u /* "WIQH" */
#define WALK_TAIL_MAGIC     0x54514957u /* "WIQT" */

enum { /* words of the header */
    WALK_H_MAGIC = 0,
    WALK_H_SEQ,           /* of the window, from 0 at START, rising by 1 for each that is sent */
    WALK_H_AT,            /* number of its first sample */
    WALK_H_CHUNKS,        /* in it, if nothing goes wrong */
    WALK_H_FORMAT,        /* enum walk_format, pick << 8, and so WALK_DSP_* << 16 */
    WALK_H_PLAN,          /* id of the plan it is from */
    WALK_H_KHZ,           /* what 0 Hz is */
    WALK_H_GAIN,          /* gain step of antennas 0 to 3, a byte each: 45 dB less 2 dB a step */
    WALK_H_POWER,         /* four words: mean |x|^2 on the 12-bit scale, as the radio measured it in an earlier window */
    WALK_H_SKIPPED = 12,  /* windows left out since START, because it was too late for them */
    WALK_H_LNA,           /* the antennas' outer amplifiers: bit n: on */
    WALK_H_TURNS,         /* 0 on USB. In a file: how often the number of a sample has begun again since the first window */
    WALK_H_CHECK,
};
enum { /* and of the trailer */
    WALK_T_MAGIC = 0,
    WALK_T_SEQ,
    WALK_T_SENT,          /* chunks that came */
    WALK_T_GOOD,          /* and how many of them, from the first on, surely were not written over while they were read */
    WALK_T_BEHIND,        /* samples the ring was at most ahead of a chunk's end when the chunk's turn came */
    WALK_T_COPY,          /* AP's cycles spent copying, */
    WALK_T_WAIT_USB,      /* waiting for USB, */
    WALK_T_WAIT_AIR,      /* and for samples */
    WALK_T_LAG,           /* samples: by how much two looks at timer and ring disagreed at START */
    WALK_T_CLIP,          /* four words: the radio's own clip counters */
    WALK_T_BEAT = 13,     /* the radio program's heartbeat */
    WALK_T_DSP,           /* bytes of blocks behind the samples; WALK_DSP_IS_* << 16 */
    WALK_T_CHECK,
};
typedef struct { uint32_t w[16]; } walk_rec;
_Static_assert(sizeof(walk_rec) == WALK_REC_BYTES && WALK_H_CHECK == 15 && WALK_T_CHECK == 15, "a record");

enum { WALK_DSP_IS_UNUSED = 0, WALK_DSP_IS_ON, WALK_DSP_IS_ABSENT /* no image was loaded, or not whole */, WALK_DSP_IS_DEAD };

/* A block of the burst from the DSP: walk_dsp_bytes(), 384 bytes a pair (docs/avatar/DSP.md: a vector that begins with the checks that fail and the passes, then the
 * data bits), and this record. It says of each word whether all its checks hold; words whose bit is 0 are not to be used, and may be left from earlier. */
#define WALK_BLOCK_MAGIC    0x42514957u /* "WIQB" */
#define WALK_BLOCKS_MAX     (4u * (24u * 384u + WALK_REC_BYTES))
enum {
    WALK_B_MAGIC = 0,
    WALK_B_SEQ,           /* the window's */
    WALK_B_WHAT,          /* block 0 to 3; WALK_DSP_* << 8; flags << 16 */
    WALK_B_GOOD,          /* bit w: word w is right */
    WALK_B_GOOD_2,        /* words 32 to 47 */
    WALK_B_DONE,          /* bit p: the DSP had a turn at pair p, words p and p + pairs */
    WALK_B_PASSES,        /* of all pairs together */
    WALK_B_BEHIND,        /* samples since the burst's end when the block was done; signed */
    WALK_B_AT,            /* the start signal's place in the window as it was found, */
    WALK_B_START,         /* and to the sample */
    WALK_B_STEP, WALK_B_UP, WALK_B_DC, /* avatar_lock's */
    WALK_B_METRIC,
    WALK_B_CYCLES,        /* the AP's, for finding the start signal and what it says */
    WALK_B_CHECK,
};
enum { /* flags */
    WALK_B_SILENT  = 1,   /* no signal in most of it: not decoded */
    WALK_B_DROPPED = 2,   /* some pairs had no turn: there was no time */
    WALK_B_LATE    = 4,   /* the ring came round before the samples were fetched, or the next window begins: what this block has not, and the later ones, are missing */
    WALK_B_DEAD    = 8,   /* the DSP did not finish */
};
_Static_assert(WALK_B_CHECK == 15, "a record");

static inline uint32_t walk_rec_sum(const walk_rec *r) {
    uint32_t s = 0x5a5a5a5au;
    for (unsigned i = 0u; i < 15u; i++) s = (s << 5 | s >> 27) ^ r->w[i];
    return s;
}
static inline void walk_rec_seal(walk_rec *r) { r->w[15] = walk_rec_sum(r); }
static inline int walk_rec_ok(const walk_rec *r, uint32_t magic) { return r->w[0] == magic && r->w[15] == walk_rec_sum(r); }

#endif /* WALK_STREAM_H */
