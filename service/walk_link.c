/*
 * walk_link.c — from USB transfers to a receiver (walk_link.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_link.h"

#include <stdlib.h>
#include <string.h>

#include "avatar_rx.h"
#include "walk_bridge.h"

_Static_assert(WALK_BURST == AVATAR_BURST && WALK_STREAM_HZ == AVATAR_RATE_HZ, "the same burst");

#ifdef WALK_TRANSFER_FUZZ_COUNTERS
walk_transfer_fuzz_hit g_fuzz_hit;

void walk_transfer_fuzz_hit_reset(void) { memset(&g_fuzz_hit, 0, sizeof g_fuzz_hit); }
const walk_transfer_fuzz_hit *walk_transfer_fuzz_hits(void) { return &g_fuzz_hit; }
#define HIT(F) (g_fuzz_hit.F++)
#else
#define HIT(F) ((void)0)
#endif

/* ---- transfers to windows ---- */

static int complete(walk_parser *p, walk_window *w) {
    const uint32_t bytes = WALK_CHUNK * walk_sample_bytes(w->head.w[WALK_H_FORMAT] & 0xffu);
    const uint32_t sent = w->tail.w[WALK_T_SENT], good = w->tail.w[WALK_T_GOOD], blocks = w->tail.w[WALK_T_DSP] & 0xffffu;
    p->open = 0;
    if (w->tail.w[WALK_T_SEQ] != w->head.w[WALK_H_SEQ] || sent > w->head.w[WALK_H_CHUNKS] || good > sent || w->bytes != (size_t)sent * bytes + blocks) {
        HIT(complete_broken);
        p->broken++;
        return 0;
    }
    const uint32_t at = w->head.w[WALK_H_AT], seq = w->head.w[WALK_H_SEQ];
    if (p->begun) {
        if (at < p->last_at && walk_diff(at, p->last_at) > 0) {
            HIT(complete_turns);
            p->turns++;
        }
        if (seq > p->last_seq + 1u) HIT(complete_lost);
        p->lost += seq - p->last_seq - 1u;
    }
    p->begun = 1;
    p->last_at = at;
    p->last_seq = seq;
    w->head.w[WALK_H_TURNS] = p->turns;
    walk_rec_seal(&w->head);
    w->chunks = good;
    w->blocks = blocks;
    p->windows++;
    if (good < w->head.w[WALK_H_CHUNKS] && !(w->head.w[WALK_H_FORMAT] >> 16 & WALK_DSP_ONLY)) HIT(complete_cut);
    p->cut += good < w->head.w[WALK_H_CHUNKS] && !(w->head.w[WALK_H_FORMAT] >> 16 & WALK_DSP_ONLY);
    HIT(complete_ok);
    return 1;
}

int walk_parse(walk_parser *p, walk_window *w, const uint8_t *data, size_t n) {
    walk_rec r;
    const size_t over = n % 1024u;
    if (over == 16u && n == 16u) { /* {magic, command, status, length} */
        uint32_t a[4];
        memcpy(a, data, sizeof a);
        if (a[0] == FPVS_MAGIC && a[1] == FPVS_CMD_STREAM) {
            HIT(parse_stream_end);
            p->ended = 1;
            p->status = a[2];
        }
        return 0;
    }
    const size_t body = over == WALK_REC_BYTES ? n - WALK_REC_BYTES : n;
    if (body) {
        if (!p->open) {
            HIT(parse_body_no_open);
            return 0; /* what is left of one that was given up */
        }
        if (w->bytes + body > w->room || (over && over != WALK_REC_BYTES)) {
            if (w->bytes + body > w->room) HIT(parse_overflow);
            else HIT(parse_bad_over);
            p->open = 0;
            p->broken++;
            return 0;
        }
        HIT(parse_body);
        memcpy(w->data + w->bytes, data, body);
        w->bytes += body;
    }
    if (over != WALK_REC_BYTES) {
        if (n) HIT(parse_partial);
        return 0;
    }
    memcpy(&r, data + body, sizeof r);
    if (walk_rec_ok(&r, WALK_TAIL_MAGIC) && p->open) {
        w->tail = r;
        HIT(parse_tail);
        return complete(p, w);
    }
    if (walk_rec_ok(&r, WALK_BLOCK_MAGIC) && p->open && w->bytes + sizeof r <= w->room) {
        HIT(parse_block);
        memcpy(w->data + w->bytes, &r, sizeof r);
        w->bytes += sizeof r;
        return 0;
    }
    if (p->open) {
        HIT(parse_bad_rec);
        p->broken++;
    }
    p->open = 0;
    if (!body && walk_rec_ok(&r, WALK_HEAD_MAGIC) && r.w[WALK_H_CHUNKS] - 1u < WALK_CHUNKS_MAX && r.w[WALK_H_AT] < WALK_STREAM_WRAP &&
        (r.w[WALK_H_FORMAT] & 0xffu) < WALK_F_COUNT) {
        HIT(parse_head);
        w->head = r;
        w->bytes = 0;
        w->chunks = 0;
        w->blocks = 0;
        p->open = 1;
    }
    return 0;
}

const uint8_t *walk_block_next(const walk_window *w, size_t *at, walk_rec *rec) {
    const size_t samples = w->bytes - w->blocks;
    /* the length of a block is in its record, which is behind it: 8, 16 or 24 pairs, all blocks of a window alike */
    const uint32_t each = walk_dsp_bytes(w->head.w[WALK_H_FORMAT] >> 16 & 0xffu);
    if (!each) {
        HIT(block_next_fail);
        return NULL;
    }
    if (*at + each + sizeof *rec > w->blocks) return NULL;
    const uint8_t *p = w->data + samples + *at;
    memcpy(rec, p + each, sizeof *rec);
    if (!walk_rec_ok(rec, WALK_BLOCK_MAGIC) || (rec->w[WALK_B_WHAT] >> 8 & 0xffu) != (w->head.w[WALK_H_FORMAT] >> 16 & 0xffu) || (rec->w[WALK_B_WHAT] & 0xffu) > 3u) {
        HIT(block_next_fail);
        return NULL;
    }
    *at += each + sizeof *rec;
    HIT(block_next_ok);
    return p;
}

/* ---- windows to a receiver ---- */

void walk_unpack(const walk_window *w, uint32_t slot, avatar_ci16 *out) {
    const uint32_t format = w->head.w[WALK_H_FORMAT] & 0xffu;
    const size_t n = (size_t)w->chunks * WALK_CHUNK;
    if (format == WALK_F_ONE16) {
        memcpy(out, w->data, n * sizeof *out);
        return;
    }
    /* the same loop three times, each with a step the compiler knows */
    const int8_t *p = (const int8_t *)w->data + 2u * slot;
#define UNPACK(step) for (size_t k = 0; k < n; k++) out[k] = (avatar_ci16){ (int16_t)(p[(step) * k] * (1 << WALK_SHIFT_8)), (int16_t)(p[(step) * k + 1] * (1 << WALK_SHIFT_8)) }
    if (format == WALK_F_QUAD8) UNPACK(8);
    else if (format == WALK_F_PAIR8) UNPACK(4);
    else UNPACK(2);
#undef UNPACK
}

int walk_find_start(const avatar_ci16 *const *x, int ants, int n, int from, int to, int *metric) {
    int best = -1;
    *metric = 0;
    while (from < to) {
        avatar_found f;
        if (!avatar_find(x, ants, n, from, to, &f)) break;
        if (f.metric > *metric) {
            *metric = f.metric;
            best = f.at;
        }
        from = f.at + 48 * AVATAR_FIND_STEP; /* as far as it looked for a better one */
    }
    return best;
}

int walk_link_open(walk_link *l, uint32_t format, uint32_t pick, const walk_receiver_ops *ops, const walk_sink *sink) {
    memset(l, 0, sizeof *l);
    l->start = -1;
    l->follow = 1;
    walk_track_init(&l->track, format, pick);
    for (uint32_t a = 0; a < walk_format_ants(format); a++) {
        l->x[a] = malloc(WALK_WINDOW_SAMPLES * sizeof *l->x[a]);
        if (!l->x[a]) {
            walk_link_close(l);
            return -1;
        }
    }
    if (ops) {
        l->rx = ops->open(sink);
        if (!l->rx) {
            walk_link_close(l);
            return -1;
        }
        l->ops = ops;
    }
    return 0;
}

static void samples_again(walk_link *l) {
    walk_track_pick(&l->track, walk_plan_pick(l->track.plan.pick));
    l->dsp_bad = 0;
}

/* A burst that the DSP decoded, without samples. The start signal's place is in the blocks' records */
static int dsp_window(walk_link *l, const walk_window *w) {
    const uint32_t at = w->head.w[WALK_H_AT], tick = (uint32_t)((walk_window_sample(w) * WALK_TICKS + WALK_PER / 2u) / WALK_PER);
    const uint32_t each = walk_dsp_bytes(w->head.w[WALK_H_FORMAT] >> 16 & 0xffu);
    size_t place = 0;
    walk_rec r;
    uint32_t right = 0;
    int changed = 0;
    l->start = -1, l->metric = 0;
    l->dsp_windows++;
    for (const uint8_t *p; (p = walk_block_next(w, &place, &r)) != NULL;) {
        const walk_dsp_result one = { .type = WALK_DSP_AVATAR, .data = p, .len = each + sizeof r, .tick = tick };
        l->start = (int)r.w[WALK_B_AT], l->metric = (int)r.w[WALK_B_METRIC];
        right += (uint32_t)__builtin_popcount(r.w[WALK_B_GOOD]) + (uint32_t)__builtin_popcount(r.w[WALK_B_GOOD_2]);
        l->dsp_words += each / 192u;
        l->dsp_flags |= r.w[WALK_B_WHAT] >> 16;
        if ((int)r.w[WALK_B_BEHIND] > l->dsp_behind) l->dsp_behind = (int)r.w[WALK_B_BEHIND];
        if (l->ops && l->ops->push_dsp) (void)l->ops->push_dsp(l->rx, &one);
    }
    l->dsp_right += right;
    l->bursts += l->start >= 0;
    l->dsp_bad = right ? 0 : l->dsp_bad + 1u;
    /* a window from before the last change says nothing of the place now */
    if (w->head.w[WALK_H_PLAN] == l->track.plan.id) changed = walk_track_window(&l->track, at, w->head.w[WALK_H_CHUNKS] * WALK_CHUNK, l->start);
    if (walk_plan_dsp(l->track.plan.pick) && (l->dsp_state != WALK_DSP_IS_ON || l->dsp_bad >= WALK_DSP_PATIENCE || !l->track.known)) {
        samples_again(l);
        changed = 1;
    }
    return changed;
}

/* Headers are not checked for a valid pick; clamp before walk_format_ant and WALK_DSP_ANT shifts. */
static uint32_t header_pick(uint32_t format, uint32_t pick) {
    static const uint8_t picks[WALK_F_COUNT] = { 1, 2, 2, 4 };
    pick = walk_plan_pick(pick);
    if (format >= WALK_F_COUNT || pick >= picks[format]) return 0;
    return pick;
}

/* The antenna whose start signal is most like itself: the DSP takes one */
static uint32_t best_antenna(const walk_link *l, uint32_t format, uint32_t pick, int n) {
    int most = -1;
    uint32_t best = 0;
    pick = header_pick(format, pick);
    for (uint32_t a = 0; a < walk_format_ants(format); a++) {
        const avatar_ci16 *const x[1] = { l->x[a] };
        avatar_found f;
        const int from = l->start > 1024 ? l->start - 1024 : 0;
        const int metric = avatar_find(x, 1, n, from, l->start + 1024, &f) ? f.metric : 0;
        if (metric > most) most = metric, best = walk_format_ant(format, pick, a);
    }
    return best;
}

int walk_link_window(walk_link *l, const walk_window *w) {
    const uint32_t format = w->head.w[WALK_H_FORMAT] & 0xffu;
    const uint32_t pick = header_pick(format, w->head.w[WALK_H_FORMAT] >> 8 & 0xffu);
    const int ants = (int)walk_format_ants(format), n = (int)(w->chunks * WALK_CHUNK);
    const uint32_t at = w->head.w[WALK_H_AT];
    if (ants > 1 && !l->x[ants - 1]) return 0;
    HIT(link_window);
    l->windows++;
    l->dsp_state = (int)(w->tail.w[WALK_T_DSP] >> 16);
    if (w->head.w[WALK_H_FORMAT] >> 16 & WALK_DSP_ONLY) {
        HIT(link_dsp_only);
        return dsp_window(l, w);
    }
    int from = 0, to = 0, changed = 0;
    HIT(link_unpack);
    for (int a = 0; a < ants; a++) walk_unpack(w, (uint32_t)a, l->x[a]);
    if (l->follow) walk_track_where(&l->track, at, (uint32_t)n, &from, &to);
    else to = n - 8192;
    l->start = walk_find_start((const avatar_ci16 *const *)l->x, ants, n, from, to, &l->metric);
    l->bursts += l->start >= 0;
    /* a window that was cut short before the place says nothing */
    if (l->follow && w->head.w[WALK_H_PLAN] == l->track.plan.id && (l->start >= 0 || w->chunks == w->head.w[WALK_H_CHUNKS]))
        changed = walk_track_window(&l->track, at, (uint32_t)n, l->start);
    if (!l->ops || n == 0) return changed;
    const uint32_t tick = (uint32_t)((walk_window_sample(w) * WALK_TICKS + WALK_PER / 2u) / WALK_PER);
    for (int a = 0; a < ants; a++) {
        const walk_iq iq = { .iq = &l->x[a]->i, .samples = (size_t)n, .rate_hz = WALK_STREAM_HZ, .tick = tick, .seq = l->seq,
                             .antenna = (uint8_t)walk_format_ant(format, pick, (uint32_t)a) };
        HIT(link_push_iq);
        (void)l->ops->push_iq(l->rx, &iq);
    }
    l->seq++;
    if (l->use_dsp && l->follow && l->start >= 0 && walk_track_locked(&l->track) && !walk_plan_dsp(l->track.plan.pick) && l->ops->dsp_how &&
        l->dsp_state != WALK_DSP_IS_ABSENT && l->dsp_state != WALK_DSP_IS_DEAD) {
        HIT(link_dsp_try);
        const uint32_t how = l->ops->dsp_how(l->rx);
        if (how) {
            HIT(link_dsp_switch);
            walk_track_pick(&l->track, l->track.plan.pick | (how | WALK_DSP_ANT(best_antenna(l, format, pick, n)) | WALK_DSP_ONLY) << 8);
            l->dsp_bad = 0;
            changed = 1;
        }
    }
    return changed;
}

void walk_link_close(walk_link *l) {
    if (l->ops && l->rx) {
        l->ops->flush(l->rx);
        l->ops->close(l->rx);
    }
    for (int a = 0; a < 4; a++) free(l->x[a]);
    memset(l, 0, sizeof *l);
}
