/*
 * avatar_engine.h: one burst through the DSP (dsp/ceva/build_avatar_dsp.py), from the sample ring to corrected words in shared memory. It runs on the AP's M7
 * beside the USB work: engine_step() does the next small thing and comes back. The angles are avatar_lead.h's.
 *
 * Order of work: a row (a symbol's samples to carriers) as soon as its samples are there, by turns with a symbol's channel and soft values or a pair of code
 * words, so that the M7 works out the next row's turns while the DSP is busy. A block's pairs are all over before the next block's soft values take their place.
 *
 * Time: samples wait in the ring for 4 ms and no longer, and the burst must be over when the next one begins. Each pair gets its share of the time that is left,
 * as passes of the decoder. If there is none, the pair is dropped. If a row's samples were written over, the rest of the burst is. Nothing here ever
 * waits for the DSP, and the ring runs on by itself in any case.
 *
 * Whoever includes this says how to get at things (the AP: ap_dsp.h; the tests: their own):
 *   ENG_PUT(at, word), ENG_GET(at)         a word of the DSP's memory
 *   ENG_NOW()                              the number of the sample that is written next
 *   ENG_PLACE()                            the ring's index of sample 0
 *   ENG_SAMPLES(to, ring index, n, kind, word)  an antenna's samples to avatar_ci16s
 *   ENG_SHARED(address)                    volatile uint32_t * to shared memory
 *   ENG_BARRIER()                          what was written is there for others
 *   ENG_CYCLES()                           a clock, for the record only
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_ENGINE_H
#define AVATAR_ENGINE_H

#include "../../gen/tg_walksnail_contract.h"
#include "../../include/avatar_dsp_map.h"
#include "../../include/avatar_lead.h"
#include "../../include/walk_stream.h"

enum {
    ENG_RING_READY = 128,        /* samples behind the write position that are surely in memory, */
    ENG_RING_OVER = 2048,        /* and before it that may be gone */
    ENG_REACH = 1024,            /* a start signal is looked for so far to either side of its place */
    ENG_JOB_MOST = 89600,        /* 4 ms: the DSP is gone */
    /* What things take, in samples of 44.6 ns: docs/avatar/DSP.md, "Time". Packets by the simulator, times 1.42 for the chip */
    ENG_ROW = 700,               /* a symbol's row and its pilots, */
    ENG_SOFT = 520,              /* its channel and soft values, 64QAM with two ports */
    ENG_PAIR = 420,              /* a pair without a pass */
    ENG_PASS = 243,
    ENG_FEW = 4
};

typedef uint32_t __attribute__((may_alias)) eng_word;

enum { ENG_IDLE, ENG_SEEK, ENG_START, ENG_RESPOND, ENG_ROWS, ENG_OVER };

typedef struct {
    uint32_t at;                 /* number of the window's first sample; the start signal is expected WALK_BEFORE_START samples on */
    uint32_t until;              /* everything is to be over then */
    uint32_t seq;
    uint32_t dsp;                /* WALK_DSP_* */
    uint32_t wide;               /* the ring has two antennas at 16 bits, not four at 8 */
} engine_burst;

typedef struct {
    int          state, dead;    /* dead: a job did not end. No other is given then */
    engine_burst b;
    avatar_lead  l;
    uint32_t     kinds_for;      /* the modulation whose kinds' addresses the DSP has, 0: none */
    uint32_t     job, job_at;    /* what runs, and since when */
    uint32_t     stale;          /* it is of a burst that was given up: what it leaves is of no use */
    int          rows, planned, follow_of;   /* rows done; the next one's words are written; whose pilots' sums are to be used before that, or -1 */
    int          row_window;
    int          next, soft;     /* the symbol whose channel is next, or the one whose soft values are if `soft` */
    int          symbols;        /* done */
    int          block, pair, pairs;    /* the block whose pairs are at work, if pair < pairs */
    int          turn_row;       /* the last job was no row */
    uint32_t     heard;          /* symbols of this block with a signal */
    uint32_t     good[2], done, passes, flags;
    uint32_t     cycles;         /* that finding the start and locking to it took */
    uint32_t     slot;           /* where the next block goes */
    uint32_t     out[AD_SLOTS], outs, outs_first;   /* blocks that are ready to be sent, by slot */
    uint32_t     bursts, lost, dropped;             /* since it began: pairs without a turn */
    /* what a burst tells the next one */
    int32_t      rate;           /* the clock's, as avatar_lead has it, from the last burst with a right word */
    int32_t      carrier;        /* where the start signal is looked for, in steps of 21.875 kHz: it is found one step to either side */
    uint32_t     right;          /* this burst had a right word */
    uint32_t     looked;         /* in this burst it was looked for at so many places before this one */
} engine;

static inline uint32_t engine_slot_at(uint32_t slot) {
    return (uint32_t)TG_S2DSP_STREAM_BOUNCE_BASE + (slot / 4u) * 0x10000u + 0x4000u + slot % 4u * AD_SLOT_BYTES;
}
static inline uint32_t eng_ports(const engine *e) { return e->b.dsp & WALK_DSP_TWO ? 2u : 1u; }
static inline uint32_t eng_mod(const engine *e) { return e->b.dsp & WALK_DSP_MOD; }       /* 1 QPSK, 2 16QAM, 3 64QAM */
static inline uint32_t eng_cells(const engine *e) {
    return (uint32_t)TG_S2DSP_DSP_TABLES_BASE + (eng_ports(e) == 2u ? AD_CELLS_2 : AD_CELLS_1) + 4u * eng_mod(e) * (eng_mod(e) - 1u) * AD_TABLE_BYTES;
}
/* Samples from the window's sample `at` until now, below 0 if that is still to come */
static inline int32_t eng_since(const engine *e, int32_t at) { return walk_diff(ENG_NOW(), walk_add(e->b.at, (uint32_t)((int32_t)WALK_STREAM_WRAP + at))); }

static inline void eng_go(engine *e, uint32_t op) {
    ENG_BARRIER();
    e->job = op;
    e->job_at = ENG_NOW();
    ENG_PUT(AD_MB_OP, op);
    ENG_BARRIER();
}

/* What the row jobs and the start signal's want to know of a window that begins at the burst's sample `at` */
static inline void eng_window(engine *e, int32_t at, const avatar_turns *turns) {
    const uint32_t ring = (uint32_t)TG_S2DSP_IQ_RING_BASE, ant = walk_dsp_antenna(e->b.dsp);
    const uint32_t i = (walk_add(e->b.at, (uint32_t)((int32_t)WALK_STREAM_WRAP + at)) + ENG_PLACE()) % WALK_RING_SAMPLES, i0 = i & ~1u;
    const uint32_t left = 8u * (WALK_RING_SAMPLES - i0), first = left < AD_FETCH_BYTES ? left : AD_FETCH_BYTES;
    const eng_word *t = (const eng_word *)turns;
    ENG_PUT(AD_FETCH, ring + 8u * i0);
    ENG_PUT(AD_FETCH + 4u, first);
    ENG_PUT(AD_FETCH + 8u, ring);
    ENG_PUT(AD_FETCH + 12u, AD_FETCH_BYTES - first);
    ENG_PUT(AD_FETCH + 16u, AD_WINDOW + 8u * (i - i0) + 4u * (e->b.wide ? ant : ant >> 1));
    ENG_PUT(AD_FETCH + 20u, e->b.wide ? 0u : 1u + (ant & 1u));
    for (uint32_t k = 0u; k < 96u; k++) ENG_PUT(AD_CARRIER + 4u * k, t[k]);
}
static inline int eng_there(const engine *e, int32_t at, int32_t n) { return eng_since(e, at + n) >= ENG_RING_READY; }
static inline int eng_gone(const engine *e, int32_t at) { return eng_since(e, at) > (int32_t)WALK_RING_SAMPLES - ENG_RING_OVER; }

static inline void eng_sizes(engine *e) {
    const int up = e->l.up, before = up >= 0 ? (16383 >> up) + 1 : 32767;
    const uint32_t both = 0x10001u;
    ENG_PUT(AD_JOB_SIZE, (uint32_t)(-before & 0xffff) * both);
    ENG_PUT(AD_JOB_SIZE + 4u, (uint32_t)before * both);
    ENG_PUT(AD_JOB_SIZE + 8u, (uint32_t)(-16383 & 0xffff) * both);
    ENG_PUT(AD_JOB_SIZE + 12u, 16383u * both);
    ENG_PUT(AD_JOB_SIZE + 16u, (uint32_t)(uint16_t)e->l.dc.i | (uint32_t)(uint16_t)e->l.dc.q << 16);
    ENG_PUT(AD_JOB_SHIFT, (uint32_t)up);
}

static inline uint32_t eng_row_at(int r) { return AD_ROWS + (uint32_t)(r % AD_ROWS_KEPT) * AD_ROW_BYTES; }
static inline uint32_t eng_comb(int first, int every) { return (every == 18 ? AD_COMB18 : AD_COMB9) + 4u * (uint32_t)((every - first % every) % every); }

static inline void eng_follow_words(const engine *e, int r) {
    const int lag = lead_lag(&e->l);
    if (r < lag) {
        ENG_PUT(AD_JOB_FOLLOW, 0u);
        return;
    }
    ENG_PUT(AD_JOB_FOLLOW, eng_row_at(r) + 4u);
    ENG_PUT(AD_JOB_FOLLOW + 4u, eng_row_at(r - lag) + 4u);
    ENG_PUT(AD_JOB_FOLLOW + 8u, eng_comb(lead_pilot(e->l.ports, r), 9) + 4u);
}

/* The next row's words. The pilots of the one before are used first; the first six rows are made without */
static inline void eng_plan_row(engine *e) {
    avatar_turns carrier, delay;
    const int r = e->rows;
    const eng_word *d = (const eng_word *)&delay;
    if (e->planned || r >= LEAD_SYMBOLS) return;
    e->row_window = lead_row(&e->l, r, &carrier, &delay);
    eng_window(e, e->row_window, &carrier);
    for (uint32_t k = 0u; k < 96u; k++) ENG_PUT(AD_DELAY + 4u * k, d[k]);
    ENG_PUT(AD_JOB_ROW, eng_row_at(r));
    ENG_PUT(AD_JOB_ROW + 4u, AD_SIGNS + 4u * (uint32_t)(31 - r % 32));
    if (r < LEAD_SEEN) ENG_PUT(AD_JOB_FOLLOW, 0u);
    else eng_follow_words(e, r);
    e->planned = 1;
}

static inline void eng_channel_words(engine *e, int r) {
    const int per = e->l.ports, first = lead_first(&e->l, r);
    uint32_t h[2];
    for (int p = 0; p < per; p++) {
        const int off = e->l.off >> p & 1;
        uint32_t to = p ? AD_JOB_GRID1 : AD_JOB_GRID0;
        h[p] = off ? AD_NO_CHANNEL : AD_CHANNEL + (uint32_t)(r / per & 1) * AD_CHANNEL_EVERY + (uint32_t)p * AD_ROW_BYTES;
        ENG_PUT(AD_JOB_H + 4u * (uint32_t)p, off ? 0u : h[p]);
        for (int odd = 0; odd < per && !off; odd++) {
            for (int k = 0; k < 3; k++) {
                const int q = first + per * k + odd;
                for (int j = 0; j < 3; j++, to += 4u) ENG_PUT(to, eng_row_at(q + 3 * per * j));
                ENG_PUT(to, per == 2 ? eng_comb(lead_port_pilot(q, p), 18) : eng_comb(lead_pilot(1, q), 9));
                to += 4u;
            }
        }
    }
    for (int s = 0; s < per; s++) {
        const uint32_t to = s ? AD_JOB_PHASE1 : AD_JOB_PHASE0;
        ENG_PUT(to, eng_row_at(r + s) + 4u);
        for (int p = 0; p < per; p++) {
            ENG_PUT(to + 4u + 8u * (uint32_t)p, h[p] + 4u);
            ENG_PUT(to + 8u + 8u * (uint32_t)p, 4u + (per == 2 ? eng_comb(lead_port_pilot(r + s, p), 18) : eng_comb(lead_pilot(1, r), 9)));
        }
        ENG_PUT(AD_JOB_EQUAL + 4u * (uint32_t)s, eng_row_at(r + s));
    }
    for (int p = 0; p < per; p++) ENG_PUT(AD_JOB_EQUAL + 4u * (uint32_t)(per + p), h[p]);
    const int k = (r - LEAD_HEAD) % LEAD_BLOCK, half = LEAD_BLOCK / 2;
    for (int s = 0; s < 2; s++) {
        for (int i = 0; i < 3; i++)
            ENG_PUT(AD_JOB_PLANE + 4u * (uint32_t)(3 * s + i), i < (int)eng_mod(e) && s < per ? AD_PLANES + (uint32_t)i * AD_PLANE_EVERY + (uint32_t)((k + s) % half) * AD_ROW_BYTES : 0u);
    }
    ENG_PUT(AD_JOB_SECOND, k >= half);
}

/* What the channel's job says of symbols r and r + 1 as a whole. A symbol without any signal gives 0 */
static inline void eng_turns(engine *e) {
    for (int s = 0; s < e->l.ports; s++) {
        const uint32_t from = s ? AD_OUT_PHASE1 : AD_OUT_PHASE0;
        const int32_t i = (int32_t)ENG_GET(from), q = (int32_t)ENG_GET(from + 4u);
        const avatar_ci16 u = avatar_unit(avatar_angle_of(i, q));
        e->heard += i || q;
        ENG_PUT(AD_JOB_TURN + 4u * (uint32_t)s, (uint32_t)(uint16_t)u.i | (uint32_t)(uint16_t)u.q << 16);
    }
}

/* A block's record behind its words, and it may go out */
static inline void eng_block_over(engine *e) {
    walk_rec r;
    for (uint32_t i = 0u; i < 16u; i++) r.w[i] = 0u;
    r.w[WALK_B_MAGIC]  = WALK_BLOCK_MAGIC;
    r.w[WALK_B_SEQ]    = e->b.seq;
    r.w[WALK_B_WHAT]   = (uint32_t)e->block | e->b.dsp << 8 | e->flags << 16;
    r.w[WALK_B_GOOD]   = e->good[0];
    r.w[WALK_B_GOOD_2] = e->good[1];
    r.w[WALK_B_DONE]   = e->done;
    r.w[WALK_B_PASSES] = e->passes;
    r.w[WALK_B_BEHIND] = (uint32_t)eng_since(e, e->l.start + LEAD_START + LEAD_SYMBOLS * LEAD_SYM);
    r.w[WALK_B_AT]     = (uint32_t)e->l.at;
    r.w[WALK_B_START]  = (uint32_t)e->l.start;
    r.w[WALK_B_STEP]   = (uint32_t)e->l.lock_step;
    r.w[WALK_B_UP]     = (uint32_t)e->l.up;
    r.w[WALK_B_DC]     = (uint32_t)(uint16_t)e->l.dc.i | (uint32_t)(uint16_t)e->l.dc.q << 16;
    r.w[WALK_B_METRIC] = (uint32_t)e->l.metric;
    r.w[WALK_B_CYCLES] = e->cycles;
    walk_rec_seal(&r);
    volatile uint32_t *to = ENG_SHARED(engine_slot_at(e->slot) + walk_dsp_bytes(e->b.dsp));
    for (uint32_t i = 0u; i < 16u; i++) to[i] = r.w[i];
    ENG_BARRIER();
    if (e->outs < AD_SLOTS) e->out[(e->outs_first + e->outs++) % AD_SLOTS] = e->slot;
    e->slot = (e->slot + 1u) % AD_SLOTS;
    e->block++;
    e->pair = e->pairs = 0;
    e->heard = e->good[0] = e->good[1] = e->done = e->passes = 0u;
    e->flags &= ~(uint32_t)WALK_B_SILENT;
}

/* The rest of the burst is given up. Its blocks are told of all the same: what comes after has to know that they are missing */
static inline void eng_give_up(engine *e, uint32_t why) {
    e->flags |= why;
    while (e->block < LEAD_BLOCKS) eng_block_over(e);
    e->state = ENG_OVER;
}

/* Passes that the next pair may take, 0: there is no time for it. Its share of what is left, but ENG_FEW at once if all the others can still be looked at then:
 * most words need no more, and what a pair does not use is for the next ones */
static inline int32_t eng_share(const engine *e) {
    const int32_t others = e->pairs - e->pair - 1 + (LEAD_BLOCKS - 1 - e->block) * 8 * (int32_t)eng_mod(e);
    const int32_t all = -walk_diff(ENG_NOW(), e->b.until) - (LEAD_SYMBOLS - e->rows) * ENG_ROW - (LEAD_SYMBOLS - LEAD_HEAD - e->symbols) * ENG_SOFT;
    int32_t n = (all / (others + 1) - ENG_PAIR) / ENG_PASS, few = (all - (others + 1) * ENG_PAIR) / ENG_PASS;
    if (few > ENG_FEW) few = ENG_FEW;
    if (n < few) n = few;
    if (e->rows < LEAD_SYMBOLS) { /* the next row's samples are not to be written over meanwhile */
        const int32_t ring = (int32_t)WALK_RING_SAMPLES - ENG_RING_OVER - 2 * (ENG_ROW + ENG_SOFT) - eng_since(e, e->row_window), most = (ring - ENG_PAIR) / ENG_PASS;
        if (n > most) n = most;
    }
    return n > 12 ? 12 : n < 0 ? 0 : n;
}

/* Volatile: the compiler would make a call of it to a library that the firmware is not linked with */
static inline void eng_clear(void *to, uint32_t bytes) {
    volatile eng_word *w = (volatile eng_word *)to;
    for (uint32_t i = 0u; i < bytes / 4u; i++) w[i] = 0u;
}
static inline void engine_init(engine *e) { eng_clear(e, sizeof *e); }

static inline void eng_learn(engine *e) {
    if (e->right) e->rate = e->l.rate;
    e->right = e->looked = 0u;
}

/* A new burst; the one before is over */
static inline void engine_begin(engine *e, const engine_burst *b) {
    eng_learn(e);
    if (b->dsp != e->b.dsp) e->rate = 0;
    e->b = *b;
    eng_clear(&e->l, sizeof e->l);
    e->l.ports = b->dsp & WALK_DSP_TWO ? 2 : 1;
    e->l.off = b->dsp & WALK_DSP_TWO ? (int)walk_dsp_off(b->dsp) : 2;
    e->rows = e->planned = e->soft = e->symbols = e->block = e->pair = e->pairs = e->turn_row = 0;
    e->follow_of = -1;
    e->next = LEAD_HEAD;
    e->heard = e->good[0] = e->good[1] = e->done = e->passes = e->flags = e->cycles = 0u;
    e->stale = e->job;
    e->outs = 0u;                       /* blocks of a burst that nobody waits for any more */
    if (e->job == AD_OP_KINDS) e->kinds_for = 0u;
    e->state = e->dead ? ENG_OVER : ENG_SEEK;
    e->bursts++;
}

/* Finds the start signal, once all that it may reach is there. The M7 does it alone: some 0.6 ms */
static inline void eng_seek(engine *e) {
    enum { STARTS = 2 * ENG_REACH / LEAD_STEP, N = (STARTS + 63) * LEAD_STEP, FROM = WALK_BEFORE_START - ENG_REACH - LEAD_QUIET };
    static avatar_ci16 x[N + LEAD_QUIET];
    static const uint16_t borders[3][2] = AD_BORDERS;
    avatar_turns t;
    if (!eng_there(e, FROM, LEAD_QUIET + N)) return;
    const uint32_t c0 = ENG_CYCLES(), ant = walk_dsp_antenna(e->b.dsp);
    const uint32_t i = (walk_add(e->b.at, FROM) + ENG_PLACE()) % WALK_RING_SAMPLES, n = N + LEAD_QUIET;
    const uint32_t n0 = WALK_RING_SAMPLES - i < n ? WALK_RING_SAMPLES - i : n;
    const uint32_t kind = e->b.wide ? 0u : 1u + (ant & 1u), word = e->b.wide ? ant : ant >> 1;
    ENG_SAMPLES(x, i, n0, kind, word);
    if (n0 < n) ENG_SAMPLES(x + n0, 0u, n - n0, kind, word);
    if (eng_gone(e, FROM) || !lead_find(&e->l, x, LEAD_QUIET, STARTS)) {
        e->lost++;
        e->cycles = ENG_CYCLES() - c0;
        e->state = ENG_OVER;
        return;
    }
    lead_level(&e->l, x);
    e->l.lock_step += e->carrier * (1 << 22);
    e->l.at += FROM;
    eng_sizes(e);
    ENG_PUT(AD_JOB_MOD, eng_mod(e));
    for (uint32_t k = 0u; k < 2u; k++) ENG_PUT(AD_JOB_BORDER + 4u * k, borders[eng_mod(e) - 1u][k] * 0x10001u);
    lead_sum_turns(&e->l, 0, &t);
    eng_window(e, lead_sum_window(&e->l, 0), &t);
    e->cycles = ENG_CYCLES() - c0;
    e->state = ENG_START;
    eng_go(e, AD_OP_START);
}

static inline void eng_lock(engine *e) {
    static avatar_ci16 cir[3][LEAD_N];
    const avatar_ci16 *const c[3] = { cir[0], cir[1], cir[2] };
    const uint32_t c0 = ENG_CYCLES();
    for (uint32_t k = 0u; k < 3u * LEAD_N; k++) ((eng_word *)cir)[k] = ENG_GET(AD_RESPONSES + 4u * k);
    const int no = lead_lock(&e->l, c);
    e->cycles += ENG_CYCLES() - c0;
    if (no) {
        /* 3 steps higher, 3 lower, and where it began: to 4 steps and a half in all, from samples that the ring still has */
        e->carrier = e->carrier > 0 ? -3 : e->carrier < 0 ? 0 : 3;
        if (++e->looked < 3u && !eng_gone(e, lead_sum_window(&e->l, 0))) {
            avatar_turns t;
            e->l.lock_step = ((int32_t)e->l.lag >> 10) + e->carrier * (1 << 22);
            lead_sum_turns(&e->l, 0, &t);
            eng_window(e, lead_sum_window(&e->l, 0), &t);
            e->state = ENG_START;
            eng_go(e, AD_OP_START);
            return;
        }
        e->lost++;
        e->state = ENG_OVER;
        return;
    }
    e->l.rate = e->rate;
    e->state = ENG_ROWS;
    eng_plan_row(e);
}

/* What the job that has ended leaves */
static inline void eng_collect(engine *e) {
    const uint32_t op = e->job;
    avatar_ci32 half[2];
    e->job = 0u;
    e->turn_row = op != AD_OP_ROW && op != AD_OP_FOLLOW;
    switch (op) {
    case AD_OP_KINDS: e->kinds_for = eng_mod(e); break;
    case AD_OP_START: {
        avatar_turns t;
        lead_sum_turns(&e->l, 1, &t);
        eng_window(e, lead_sum_window(&e->l, 1), &t);
        e->state = ENG_RESPOND;
        eng_go(e, AD_OP_RESPOND);
        break;
    }
    case AD_OP_RESPOND: eng_lock(e); break;
    case AD_OP_ROW:
        if (eng_gone(e, e->row_window)) {
            eng_give_up(e, WALK_B_LATE);
            return;
        }
        e->planned = 0;
        if (e->rows++ < LEAD_SEEN) {
            if (e->rows == LEAD_SEEN) e->follow_of = lead_lag(&e->l);  /* now those that have an earlier one, one after the other */
            break;
        }
        /* fall through */
    case AD_OP_FOLLOW:
        for (uint32_t i = 0u; i < 2u; i++) half[i] = (avatar_ci32){ (int32_t)ENG_GET(AD_OUT_FOLLOW + 8u * i), (int32_t)ENG_GET(AD_OUT_FOLLOW + 8u * i + 4u) };
        lead_follow(&e->l, half);
        if (op == AD_OP_FOLLOW) e->follow_of++;
        break;
    case AD_OP_CHANNEL1: case AD_OP_CHANNEL2:
        eng_turns(e);
        e->soft = 1;
        break;
    case AD_OP_SOFT1: case AD_OP_SOFT2:
        e->soft = 0;
        e->next += e->l.ports;
        e->symbols += e->l.ports;
        if ((e->next - LEAD_HEAD) % LEAD_BLOCK == 0) {
            if (e->heard < LEAD_BLOCK / 2) { /* zeros satisfy every check: they must not be asked. silent() in avatar_rx.c */
                e->flags |= WALK_B_SILENT;
                eng_block_over(e);
            } else e->pairs = 8 * (int)eng_mod(e);
        }
        break;
    case AD_OP_PAIR: {
        const uint32_t fails = ENG_GET(AD_FAILS), p = (uint32_t)e->pair, q = p + (uint32_t)e->pairs;
        if (!(fails & 0xffffu)) e->good[0] |= 1u << p;
        if (!(fails >> 16)) e->good[q / 32u] |= 1u << q % 32u;
        e->right |= !(fails & 0xffffu) || !(fails >> 16);
        e->done |= 1u << p;
        e->passes += ENG_GET(AD_TRIES);
        e->pair++;
        break;
    }
    default: break;
    }
}

/* The next job that is no row, if there is one: nonzero */
static inline int eng_other(engine *e) {
    while (e->pair < e->pairs) {
        const int32_t passes = eng_share(e);
        if (passes < 1) {
            e->dropped++;
            e->flags |= WALK_B_DROPPED;
            e->pair++;
            continue;
        }
        ENG_PUT(AD_MOST, (uint32_t)passes);
        ENG_PUT(AD_MB_EXT, eng_cells(e) + (uint32_t)e->pair * AD_TABLE_BYTES);
        ENG_PUT(AD_MB_TO, engine_slot_at(e->slot) + (uint32_t)e->pair * AD_PAIR_BYTES);
        eng_go(e, AD_OP_PAIR);
        return 1;
    }
    if (e->pairs) {
        eng_block_over(e);
        e->flags &= ~(uint32_t)WALK_B_DROPPED;
    }
    if (e->soft) {
        eng_go(e, e->l.ports == 2 ? AD_OP_SOFT2 : AD_OP_SOFT1);
        return 1;
    }
    if (e->next < LEAD_SYMBOLS && e->rows >= lead_first(&e->l, e->next) + lead_rows(&e->l)) {
        eng_channel_words(e, e->next);
        eng_go(e, e->l.ports == 2 ? AD_OP_CHANNEL2 : AD_OP_CHANNEL1);
        return 1;
    }
    return 0;
}

static inline int eng_row(engine *e) {
    if (e->follow_of >= 0 && e->follow_of < LEAD_SEEN) {
        eng_follow_words(e, e->follow_of);
        eng_go(e, AD_OP_FOLLOW);
        return 1;
    }
    e->follow_of = -1;
    if (e->rows >= LEAD_SYMBOLS) return 0;
    /* it takes the place of one 24 before */
    if (e->next < LEAD_SYMBOLS && e->rows >= lead_first(&e->l, e->next) + AD_ROWS_KEPT) return 0;
    eng_plan_row(e);
    if (eng_gone(e, e->row_window)) {
        eng_give_up(e, WALK_B_LATE);
        return 1;
    }
    if (!eng_there(e, e->row_window, LEAD_FFT + 2)) return 0;
    eng_go(e, AD_OP_ROW);
    return 1;
}

/* To be called again and again. Nonzero: the burst is over, though blocks may wait to be sent */
static inline int engine_step(engine *e) {
    if (e->state == ENG_IDLE || e->state == ENG_OVER) return 1;
    if (walk_diff(ENG_NOW(), e->b.until) > 0) { /* what still runs ends by itself */
        if (e->state == ENG_ROWS) eng_give_up(e, WALK_B_LATE);
        e->state = ENG_OVER;
        return 1;
    }
    if (e->job) {
        if (ENG_GET(AD_MB_OP)) {
            /* The DSP is at work. What the next row wants can be worked out, unless a row is what it does */
            if (e->state == ENG_ROWS && e->job != AD_OP_ROW && e->job != AD_OP_FOLLOW && e->follow_of < 0) eng_plan_row(e);
            if (walk_diff(ENG_NOW(), e->job_at) > ENG_JOB_MOST) {
                e->dead = 1;
                if (e->state == ENG_ROWS) eng_give_up(e, WALK_B_DEAD);
                e->state = ENG_OVER;
            }
            return e->state == ENG_OVER;
        }
        if (e->stale) {
            e->stale = e->job = 0u;
            return 0;
        }
        eng_collect(e);
        if (e->job || e->state == ENG_OVER) return e->state == ENG_OVER;
    }
    if (e->kinds_for != eng_mod(e)) {
        ENG_PUT(AD_MB_EXT, (uint32_t)TG_S2DSP_DSP_TABLES_BASE + (eng_mod(e) - 1u) * AD_KINDS_BYTES);
        eng_go(e, AD_OP_KINDS);
        return 0;
    }
    if (e->state == ENG_SEEK) {
        eng_seek(e);
        return e->state == ENG_OVER;
    }
    if (e->turn_row) {
        if (eng_row(e)) return e->state == ENG_OVER;
        (void)eng_other(e);
    } else if (!eng_other(e)) (void)eng_row(e);
    if (!e->job && e->block == LEAD_BLOCKS) e->state = ENG_OVER;
    return e->state == ENG_OVER;
}

#endif /* AVATAR_ENGINE_H */
