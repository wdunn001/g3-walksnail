/*
 * avatar_lead.h: what the radio's M7 works out between the DSP's jobs (docs/avatar/DSP.md): where a burst begins, how each symbol's samples are turned, how
 * carrier and clock go on, which rows a symbol's channel is from. One antenna. The same numbers as avatar_rx.c with cfg.ants = 1, which is what
 * test/avatar_lead_test.c holds it to.
 *
 * No library and no 64-bit division: the AP firmware is linked without either.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_LEAD_H
#define AVATAR_LEAD_H

#include "avatar_angle.h"
#include "avatar_fx.h"

enum {
    LEAD_FFT = 2048, LEAD_CP = 256, LEAD_SYM = 2304, LEAD_START = 4096, LEAD_N = 1024, LEAD_SYMBOLS = 50, LEAD_HEAD = 2, LEAD_BLOCK = 12, LEAD_BLOCKS = 4,
    LEAD_SEEN = 6,             /* rows before the follower begins */
    LEAD_EARLY = 48, LEAD_CENTRE = 80, LEAD_STEP = 64,
    LEAD_QUIET = 2560, LEAD_DC = 2048,   /* the DC is measured from so many samples ahead of the start signal on, over so many */
    LEAD_STARTS = 32           /* places 64 apart that are looked at for a start signal, at most */
};

typedef struct {
    int         ports, off;    /* 1 or 2; bit p: port p sends nothing */
    int         at, metric;    /* the start signal as it was found, in the window */
    avatar_turn lag;
    uint32_t    power;
    int         up;            /* avatar_lock's */
    avatar_ci16 dc;
    int         start;
    int32_t     lock_step;
    uint32_t    peak, mean;
    int32_t     step, late, rate;
    avatar_turn phase;
    int         window;
} avatar_lead;

/* n / d, rounded down */
static inline uint64_t lead_div(uint64_t n, uint32_t d) {
    uint64_t q = 0, r = 0;
    int k = avatar_log2_of(n);
    if (!d) return ~0ull;
    if (!(n >> 32)) return (uint32_t)n / d;
    for (; k >= 0; k--) {
        r = r << 1 | (n >> k & 1u);
        q <<= 1;
        if (r >= d) r -= d, q |= 1u;
    }
    return q;
}
static inline int64_t lead_div_to_0(int64_t n, uint32_t d) { return n < 0 ? -(int64_t)lead_div((uint64_t)-n, d) : (int64_t)lead_div((uint64_t)n, d); }

/* avatar_find() from `from` on, over `starts` places. Reads from + 64 (starts + 63) samples */
static inline int lead_find(avatar_lead *l, const avatar_ci16 *x, int from, int starts) {
    enum { WIDE = 48, ON = 16, GROUP = 48 };
    static avatar_ci32 with[LEAD_STARTS + WIDE];
    static int32_t own[LEAD_STARTS + WIDE + ON];
    const int steps = starts + WIDE - 1;
    int most = 0, down = 0, best = -1, metric = 0;
    if (starts <= 0 || starts > LEAD_STARTS) return 0;
    x += from;
    for (int k = 0; k < (steps + ON) * LEAD_STEP; k++) {
        const int i = x[k].i < 0 ? -x[k].i : x[k].i, q = x[k].q < 0 ? -x[k].q : x[k].q;
        most = i > most ? i : most;
        most = q > most ? q : most;
    }
    while (most >> down > 2047) down++;
    for (int s = 0; s < steps + ON; s++) {
        const avatar_ci16 *a = x + s * LEAD_STEP, *b = a + LEAD_N;
        const int both = s < steps;
        int32_t ma = 0, na = 0, mb = 0, nb = 0, re = 0, im = 0, sum = 0;
        for (int k = 0; k < LEAD_STEP; k++) ma += a[k].i >> down, na += a[k].q >> down;
        for (int k = 0; k < LEAD_STEP && both; k++) mb += b[k].i >> down, nb += b[k].q >> down;
        ma >>= 6, na >>= 6, mb >>= 6, nb >>= 6;
        for (int k = 0; k < LEAD_STEP; k++) {
            const int32_t ai = (a[k].i >> down) - ma, aq = (a[k].q >> down) - na;
            sum += ai * ai + aq * aq;
            if (!both) continue;
            const int32_t bi = (b[k].i >> down) - mb, bq = (b[k].q >> down) - nb;
            re += bi * ai + bq * aq, im += bq * ai - bi * aq;
        }
        own[s] = sum >> 6;
        if (both) with[s] = (avatar_ci32){ re >> 6, im >> 6 };
    }
    for (int s = 0; s < starts && (best < 0 || s < best + GROUP); s++) {
        int64_t i = 0, q = 0, power = 0;
        for (int k = 0; k < WIDE; k++) i += with[s + k].i, q += with[s + k].q, power += (int64_t)own[s + k] + own[s + k + ON];
        const uint64_t all = (uint64_t)power;
        power >>= 1;
        if (!power) continue;
        i = lead_div_to_0(i * 32768, (uint32_t)power), q = lead_div_to_0(q * 32768, (uint32_t)power);
        const int one = (int)((uint64_t)(i * i + q * q) >> 15);
        if (one < 1024 || one <= metric) continue;
        metric = one, best = s;
        l->lag = avatar_angle_of(i, q);
        l->power = (uint32_t)lead_div(all << (2 * down), 2 * WIDE);
    }
    if (best < 0) return 0;
    l->at = from + best * LEAD_STEP;
    l->metric = metric;
    return 1;
}

/* avatar_lock_on() up to its transforms: scale, DC, carrier. x begins at the window's sample `base` */
static inline int16_t lead_scaled(int16_t v, int up) { return up >= 0 ? avatar_clip((int32_t)v * (1 << up), 16383) : avatar_clip(v >> -up, 16383); }
static inline void lead_level(avatar_lead *l, const avatar_ci16 *x) {
    const int p = avatar_log2_of(l->power), up = p < 0 ? 0 : p > 24 ? -((p - 23) / 2) : (24 - p) / 2;
    int32_t i = 0, q = 0;
    l->up = up > 14 ? 14 : up;
    l->dc = (avatar_ci16){ 0, 0 };
    if (l->at >= LEAD_QUIET) {
        for (int k = l->at - LEAD_QUIET; k < l->at - LEAD_QUIET + LEAD_DC; k++) i += lead_scaled(x[k].i, l->up), q += lead_scaled(x[k].q, l->up);
        l->dc = (avatar_ci16){ (int16_t)((i + LEAD_DC / 2) >> 11), (int16_t)((q + LEAD_DC / 2) >> 11) };
    }
    l->lock_step = (int32_t)l->lag >> 10;
    l->peak = l->mean = 0;
}
/* The start signal's samples that are summed up: 2 windows of 2048, of which the second one's last half is not used */
static inline int lead_sum_window(const avatar_lead *l, int half) { return l->at + LEAD_N / 2 + half * LEAD_FFT; }
static inline void lead_sum_turns(const avatar_lead *l, int half, avatar_turns *t) {
    avatar_turns_of(t, (uint32_t)l->lock_step * (uint32_t)(half * LEAD_FFT), (uint32_t)l->lock_step, LEAD_FFT);
}

/* The rest of it, from the three impulse responses, a carrier 21.875 kHz lower, right and higher; 0: locked, -1: that was no start signal */
static inline int lead_lock(avatar_lead *l, const avatar_ci16 *const cir[3]) {
    int best_w = 0, best = -1;
    for (int w = -1; w <= 1; w++) {
        static uint32_t power[LEAD_N];
        const avatar_ci16 *c = cir[w + 1];
        uint64_t all = 0;
        int top = 0;
        for (int k = 0; k < LEAD_N; k++) {
            power[k] = (uint32_t)((c[k].i * c[k].i + c[k].q * c[k].q) >> 4);
            all += power[k];
            if (power[k] > power[top]) top = k;
        }
        if (best >= 0 && power[top] <= l->peak) continue;
        l->peak = power[top], l->mean = (uint32_t)(all >> 10), best_w = w;
        best = top;
        for (int k = 1; k <= 192; k++) {
            const uint32_t v = power[(top - k) & (LEAD_N - 1)];
            if (v >= l->peak >> 4 && v >= 16u * l->mean) best = top - k;
        }
    }
    if (l->peak < 16u * (l->mean ? l->mean : 1u)) return -1;
    l->start = l->at - LEAD_N / 2 + (best < 0 ? best + LEAD_N : best);
    l->lock_step += best_w * (1 << 22);
    l->step = l->lock_step;
    l->late = l->rate = 0;
    l->phase = 0;
    l->window = l->start + LEAD_START + LEAD_CP - LEAD_EARLY;
    return 0;
}

/* avatar_row_next(): where symbol r's window begins, and its turns */
static inline int lead_row(avatar_lead *l, int r, avatar_turns *carrier, avatar_turns *delay) {
    const int window = l->start + LEAD_START + LEAD_CP - LEAD_EARLY + r * LEAD_SYM + (l->late >> 16);
    if (r) l->phase += (uint32_t)l->step * (uint32_t)(window - l->window);
    l->window = window;
    avatar_turns_of(carrier, l->phase, (uint32_t)l->step, LEAD_FFT);
    const uint32_t tone = (uint32_t)-(((LEAD_CENTRE << 16) + (l->late & 0xffff)) * 32);
    avatar_turns_of(delay, tone * (uint32_t)-864, tone, 1729);
    l->late += l->rate >> 8;
    return window;
}

static inline int lead_lag(const avatar_lead *l) { return 3 * l->ports; }
/* avatar_follow_by() */
static inline void lead_follow(avatar_lead *l, const avatar_ci32 half[2]) {
    const int lag = lead_lag(l), slow = l->ports == 2 ? 4 : 3;
    const int32_t turned = (int32_t)avatar_angle_of((int64_t)half[0].i + half[1].i, (int64_t)half[0].q + half[1].q);
    const int32_t tilt = (int32_t)(avatar_angle_of(half[1].i, half[1].q) - avatar_angle_of(half[0].i, half[0].q));
    l->step += turned / (lag * LEAD_SYM * (1 << slow));
    l->rate -= tilt / (108 * lag * (1 << slow)); /* 2048 / (864 * 256) is 1 / 108 */
}

/* Symbol r's channel, or r's and r + 1's: from which row on, so many rows */
static inline int lead_first(const avatar_lead *l, int r) {
    const int all = LEAD_SYMBOLS / l->ports, first = r / l->ports - 4;
    return l->ports * (first < 0 ? 0 : first > all - 9 ? all - 9 : first);
}
static inline int lead_rows(const avatar_lead *l) { return 9 * l->ports; }

/* The first pilot's place in a row, K = -864 being 0; and one port's of two. PROTOCOL.md, 4.1 and 4.3 */
static inline int lead_pilot(int ports, int r) { return ports == 2 ? (8 + 3 * (r / 2)) % 9 : (8 + 6 * r) % 9; }
static inline int lead_port_pilot(int r, int port) {
    const int first = lead_pilot(2, r), even = (r / 2 % 3 == 2) ^ (r & 1) ^ port;
    return first % 2 == even ? first + 9 : first;
}

#endif
