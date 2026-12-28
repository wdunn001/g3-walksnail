/*
 * avatar_rx.h: the reference receiver for the Walksnail Avatar's 20 MHz video burst: samples in, corrected data bytes of four blocks out.
 *
 * Integers only, with the operations the CEVA-XC DSP has (avatar_fx.h). Every stage is a function of its own with its results kept in avatar_burst, so that a DSP
 * kernel can take a stage over and be compared to the bit. Formats, scales and what each stage costs in sensitivity: docs/avatar-rx.md.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_RX_H
#define AVATAR_RX_H

#include "avatar_fx.h"
#include "avatar_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    AVATAR_ANTS = 4,          /* receive antennas, at most */
    AVATAR_EARLY = 48,        /* a transform's window begins so many samples ahead of the first path's */
    AVATAR_CENTRE = 80,       /* the delay in the window that is turned out of the tones: the channel filter passes 32 to 128 */
    AVATAR_QUIET = 2560,      /* samples wanted ahead of a burst, to measure the DC there */
    AVATAR_FIND_STEP = 64,
    AVATAR_SEEN = 6           /* symbols looked at to find the pilot layout */
};

typedef struct {
    int ants;     /* 1..AVATAR_ANTS */
    int wide;     /* 1: the channel over 9 symbols (two ports: 9 pairs), 0: over 3 (3 pairs), for a channel that changes fast */
    int again;    /* 1: a block with wrong words is done again with the channel over 3 symbols, and what is right then is taken */
    int passes;   /* of the code words' decoder, at most */
    int whole;    /* carrier offsets tried: up to so many steps of 21.875 kHz either side, beyond the +-10.9 kHz the start signal tells */
    int follow;   /* 1: carrier and sample clock are followed through the burst */
    int common;   /* 1: each symbol's common phase is taken out */
    int weigh;    /* 1: antennas count by their noise */
    int limit;    /* a soft value is at most so large, 0: no limit */
    int ports;    /* 1 or 2, 0: found out */
    int mod;      /* an avatar_mod, -1: found out */
    int first, end; /* only symbols first..end - 1 are on air, whole blocks; end 0: all */
} avatar_config;
avatar_config avatar_config_usual(int ants);

/* 1. Where the start signal is. `metric` is how alike it is to itself 1024 samples on, squared: 32768 is without noise. */
typedef struct {
    int         at;      /* its first sample, within some 100 */
    int         metric;  /* of all antennas, each by its own power, or of the best one alone */
    avatar_turn lag;     /* the turn from one repeat to the next */
    uint32_t    power;   /* of the strongest antenna, |x|^2 a sample */
} avatar_found;
/* Looks at starts from `from` to before `to`, 64 apart; reads up to to + 4096. Returns 1 for the best of the first group over the threshold, 1/32. */
int avatar_find(const avatar_ci16 *const *x, int ants, int n, int from, int to, avatar_found *f);

/* 2. What the symbols' windows need */
typedef struct {
    int         up;                /* samples are taken times 2^up: at most 16383 after that */
    avatar_ci16 dc[AVATAR_ANTS];   /* on that scale */
    int         start;             /* the first path's first sample of the start signal */
    int32_t     step;              /* the carrier's turn a sample */
    uint32_t    peak, mean;        /* of the impulse response's power */
} avatar_lock;

typedef struct {
    int      found;       /* an avatar_mod */
    uint64_t good;        /* bit w: all checks of code word w hold */
    int      words;
    int      failing;     /* checks that fail in all its words before anything is corrected, and */
    int      turned;      /* bits the decoder changed in the words that are right. 0 on a clean signal, or a rule of ours is wrong */
    uint8_t  data[AVATAR_BLOCK_BYTES_MAX]; /* 144 bytes a word, the scrambler taken off */
} avatar_block;

typedef struct {
    avatar_config cfg;
    avatar_lock   lock;
    int           ports;
    int           off;                     /* bit p: port p sends nothing */

    /* follower: where symbol r's window is and how its samples are turned */
    int32_t       step;                    /* turn a sample */
    int32_t       late, rate;              /* 2^-16 samples; 2^-24 samples a symbol */
    avatar_turn   phase;                   /* at the next window's first sample */
    int           window;                  /* the last window's first sample */

    avatar_ci16   row[AVATAR_ANTS][AVATAR_SYMBOLS][AVATAR_TONES];   /* 3. tones, in place, carrier and delay turned out */
    avatar_ci16   pilot[AVATAR_ANTS][AVATAR_SYMBOLS][AVATAR_PILOTS]; /* 4. their signs taken off */
    avatar_ci16   h[2][AVATAR_ANTS][AVATAR_TONES];                  /* 5. the channel, for the last symbol done. 12 times the rows' scale */
    int32_t       weight[AVATAR_ANTS];                              /* of an antenna, Q15 */
    avatar_ci16   soft[AVATAR_BLOCK_SYMS][AVATAR_DATA];             /* 6. of the last block done */
    int16_t       gain[AVATAR_BLOCK_SYMS][AVATAR_DATA];             /*    what a point of size 1 is there, times 3 */
    uint64_t      signal, noise;                                    /* by the pilots, summed up over the data symbols; same scale */
    avatar_block  block[AVATAR_BLOCKS];
} avatar_burst;

/* The stages in their order. avatar_receive() is all of them. */
int  avatar_lock_on(avatar_burst *b, const avatar_ci16 *const *x, int n, const avatar_found *f); /* 0, or -1: that was no start signal */
void avatar_lock_at(avatar_burst *b, const avatar_ci16 *const *x, int n, int start); /* for a signal without one, that is known to begin at `start` */
/*    What a DSP needs to know for that: where the window begins, how its samples are turned and how its tones are. avatar_row() begins with this. */
typedef struct { int window; avatar_turns carrier, delay; } avatar_row_plan;
void avatar_row_next(avatar_burst *b, int r, avatar_row_plan *p);
void avatar_row(avatar_burst *b, const avatar_ci16 *const *x, int n, int r);    /* 3. symbol r to b->row. Samples beyond n count as 0 */
void avatar_layout(avatar_burst *b);                                            /*    after the first 6 rows: the ports */
void avatar_pilots(avatar_burst *b, int r);                                     /* 4. b->pilot[..][r], */
void avatar_follow(avatar_burst *b, int r);                                     /*    and what they say of carrier and clock */
/*    That in two parts, the pilots against those a while before, for K below 0 and above; and what follows from the two sums */
int  avatar_follow_lag(const avatar_burst *b);
void avatar_follow_sums(const avatar_burst *b, int r, avatar_ci32 half[2]);
void avatar_follow_by(avatar_burst *b, const avatar_ci32 half[2]);
void avatar_channel(avatar_burst *b, int r);                                    /* 5. b->h for symbol r (two ports: r and r + 1, r even) */
void avatar_weigh(avatar_burst *b, int r);                                      /*    b->weight by what is left of the pilots of symbol r */
avatar_ci32 avatar_phase_sum(const avatar_burst *b, int r);                     /*    symbol r's pilots along the channel: its angle is taken out */
void avatar_equalise(avatar_burst *b, int r);                                   /* 6. symbol r (r and r + 1) to b->soft and b->gain */
/* 7. A code word's soft values, > 0: a 0. As sent: the parity half is not turned over */
void avatar_word_soft(const avatar_burst *b, avatar_mod m, int word, int16_t llr[AVATAR_CODE_N]);
avatar_mod avatar_find_mod(const avatar_burst *b, int *failing); /* the one whose words fail the fewest checks, of 4 words' 4608 */
void avatar_decode(avatar_burst *b, int block, avatar_mod m);    /* 8. b->soft to b->block[block] */

/* Returns -1 if there is no burst at f, else how many code words of the four blocks are right. */
int avatar_receive(avatar_burst *b, const avatar_config *cfg, const avatar_ci16 *const *x, int n, const avatar_found *f);
int avatar_receive_locked(avatar_burst *b, const avatar_ci16 *const *x, int n); /* the same behind stage 2: b->cfg and b->lock are set */

#ifdef __cplusplus
}
#endif
#endif
