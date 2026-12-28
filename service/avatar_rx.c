/*
 * avatar_rx.c: the reference receiver (avatar_rx.h, docs/avatar-rx.md).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_rx.h"

#include <stdlib.h>
#include <string.h>


typedef avatar_ci16 c16;

avatar_config avatar_config_usual(int ants) {
    return (avatar_config){ .ants = ants, .wide = 1, .again = 1, .passes = 12, .whole = 1, .follow = 1, .common = 1, .weigh = 1, .limit = 0, .ports = 0, .mod = -1 };
}

/* ---- 1. the start signal ---- */

typedef struct { avatar_ci32 with; int32_t own; } step_sums; /* 64 samples: by those 1024 on, and their power */

static step_sums one_step(const c16 *x, int down) {
    step_sums s = { { 0, 0 }, 0 };
    int32_t mean[4] = { 0 };
    const c16 *late = x + AVATAR_START_SYM;
    for (int k = 0; k < AVATAR_FIND_STEP; k++) {
        mean[0] += x[k].i >> down, mean[1] += x[k].q >> down, mean[2] += late[k].i >> down, mean[3] += late[k].q >> down;
    }
    for (int k = 0; k < AVATAR_FIND_STEP; k++) {
        const int32_t ai = (x[k].i >> down) - (mean[0] >> 6), aq = (x[k].q >> down) - (mean[1] >> 6);
        const int32_t bi = (late[k].i >> down) - (mean[2] >> 6), bq = (late[k].q >> down) - (mean[3] >> 6);
        s.with.i += bi * ai + bq * aq, s.with.q += bq * ai - bi * aq;
        s.own += ai * ai + aq * aq;
    }
    return s;
}

int avatar_find(const avatar_ci16 *const *x, int ants, int n, int from, int to, avatar_found *f) {
    enum { WIDE = 3 * AVATAR_START_SYM / AVATAR_FIND_STEP, ON = AVATAR_START_SYM / AVATAR_FIND_STEP, GROUP = 48 };
    if (to > n - AVATAR_START) to = n - AVATAR_START;
    if (from < 0) from = 0;
    const int starts = (to - from + AVATAR_FIND_STEP - 1) / AVATAR_FIND_STEP;
    if (starts <= 0) return 0;
    const int steps = starts + WIDE - 1;
    int most = 0;
    for (int a = 0; a < ants; a++) {
        for (int k = from; k < from + (steps + ON) * AVATAR_FIND_STEP; k++) {
            const int i = abs(x[a][k].i), q = abs(x[a][k].q);
            most = i > most ? i : most;
            most = q > most ? q : most;
        }
    }
    int down = 0;
    while (most >> down > 2047) down++;
    /* each step's sums, 1/64: a window's stay within 31 bits */
    avatar_ci32 (*with)[AVATAR_ANTS] = malloc((size_t)steps * sizeof *with);
    int32_t (*own)[AVATAR_ANTS] = malloc((size_t)(steps + ON) * sizeof *own);
    if (!with || !own) {
        free(with);
        free(own);
        return 0;
    }
    memset(with, 0, (size_t)steps * sizeof *with);
    memset(own, 0, (size_t)(steps + ON) * sizeof *own);
    for (int a = 0; a < ants; a++) {
        for (int s = 0; s < steps; s++) {
            const step_sums one = one_step(x[a] + from + s * AVATAR_FIND_STEP, down);
            with[s][a] = (avatar_ci32){ one.with.i >> 6, one.with.q >> 6 };
            own[s][a] = one.own >> 6;
        }
        for (int s = steps; s < steps + ON; s++) {
            int64_t sum = 0;
            int32_t mi = 0, mq = 0;
            const c16 *p = x[a] + from + s * AVATAR_FIND_STEP;
            for (int k = 0; k < AVATAR_FIND_STEP; k++) mi += p[k].i >> down, mq += p[k].q >> down;
            for (int k = 0; k < AVATAR_FIND_STEP; k++) {
                const int32_t i = (p[k].i >> down) - (mi >> 6), q = (p[k].q >> down) - (mq >> 6);
                sum += i * i + q * q;
            }
            own[s][a] = (int32_t)(sum >> 6);
        }
    }
    int best = -1, metric = 0;
    for (int s = 0; s < starts && (best < 0 || s < best + GROUP); s++) {
        /* Each antenna by its own power, so that a noisy one does not drown the others: all together, or the best one alone */
        int64_t i[AVATAR_ANTS + 1] = { 0 }, q[AVATAR_ANTS + 1] = { 0 }; /* Q15; the last one is the sum */
        int heard = 0, m = 0, from_which = 0;
        for (int a = 0; a < ants; a++) {
            int64_t power = 0;
            for (int k = 0; k < WIDE; k++) i[a] += with[s + k][a].i, q[a] += with[s + k][a].q, power += (int64_t)own[s + k][a] + own[s + k + ON][a];
            power >>= 1;
            if (!power) continue;
            i[a] = i[a] * 32768 / power, q[a] = q[a] * 32768 / power;
            i[ants] += i[a], q[ants] += q[a], heard++;
        }
        for (int a = 0; a <= ants && heard; a++) {
            const int by = a == ants ? heard : 1, one = (int)((i[a] * i[a] + q[a] * q[a]) / (32768 * by * by));
            if (one > m) m = one, from_which = a;
        }
        if (m < 1024 || m <= metric) continue; /* 1/32: a signal 7 dB below the noise */
        metric = m, best = s;
        f->lag = avatar_angle(i[from_which], q[from_which]);
        f->power = 0;
        for (int a = 0; a < ants; a++) {
            uint64_t p = 0;
            for (int k = 0; k < WIDE; k++) p += (uint64_t)own[s + k][a] + (uint64_t)own[s + k + ON][a];
            p = (p << (2 * down)) / (2 * WIDE);
            f->power = p > f->power ? (uint32_t)p : f->power;
        }
    }
    free(with);
    free(own);
    if (best < 0) return 0;
    f->at = from + best * AVATAR_FIND_STEP;
    f->metric = metric;
    return 1;
}

/* ---- 2. lock ---- */

static int16_t scaled(int16_t v, int up) {
    return up >= 0 ? avatar_clip((int32_t)v * (1 << up), 16383) : avatar_clip(v >> -up, 16383);
}
static c16 sample(const avatar_lock *l, const c16 *x, int a, int n, int at) {
    if (at < 0 || at >= n) return (c16){ 0, 0 };
    return (c16){ avatar_clip(scaled(x[at].i, l->up) - l->dc[a].i, 16383), avatar_clip(scaled(x[at].q, l->up) - l->dc[a].q, 16383) };
}

/* RMS of I and of Q 2048 to 4095: |x|^2 is 2^23 to 2^25 */
static int scale_of(uint32_t power) {
    const int p = avatar_log2(power), up = p < 0 ? 0 : p > 24 ? -((p - 23) / 2) : (24 - p) / 2;
    return up > 14 ? 14 : up;
}

static void begin(avatar_burst *b) {
    b->step = b->lock.step;
    b->late = b->rate = 0;
    b->phase = 0;
    b->window = b->lock.start + AVATAR_START + AVATAR_CP - AVATAR_EARLY;
    b->signal = b->noise = 0;
    for (int a = 0; a < AVATAR_ANTS; a++) b->weight[a] = 32768;
}

int avatar_lock_on(avatar_burst *b, const avatar_ci16 *const *x, int n, const avatar_found *f) {
    enum { N = AVATAR_START_SYM, SKIP = N / 2, DC = 2048, GAP = AVATAR_QUIET - DC };
    const avatar_phy *phy = avatar_phy_get();
    avatar_lock *l = &b->lock;
    memset(l, 0, sizeof *l);
    l->up = scale_of(f->power);
    if (f->at >= AVATAR_QUIET) {
        for (int a = 0; a < b->cfg.ants; a++) {
            int32_t i = 0, q = 0;
            for (int k = f->at - AVATAR_QUIET; k < f->at - GAP; k++) i += scaled(x[a][k].i, l->up), q += scaled(x[a][k].q, l->up);
            l->dc[a] = (c16){ (int16_t)((i + DC / 2) >> 11), (int16_t)((q + DC / 2) >> 11) };
        }
    }
    const int32_t step = (int32_t)f->lag >> 10;
    static _Thread_local c16 sum[N], bins[AVATAR_ANTS][N], one[N], cir[N];
    static _Thread_local uint32_t power[N];
    avatar_turns t[3];
    for (int k = 0; k < 3; k++) avatar_turns_make(&t[k], (uint32_t)step * (uint32_t)(k * N), (uint32_t)step, N);
    const int at = f->at + SKIP;
    for (int a = 0; a < b->cfg.ants; a++) {
        for (int k = 0; k < N; k++) {
            sum[k] = (c16){ 0, 0 };
            for (int rep = 0; rep < 3; rep++) {
                const c16 v = avatar_mulc(sample(l, x[a], a, n, at + rep * N + k), avatar_turns_at(&t[rep], k));
                sum[k].i = (int16_t)(sum[k].i + (v.i >> 2)), sum[k].q = (int16_t)(sum[k].q + (v.q >> 2));
            }
        }
        avatar_fft(sum, bins[a], N);
    }
    int best_w = 0, best = -1;
    for (int w = -b->cfg.whole; w <= b->cfg.whole; w++) {
        memset(power, 0, sizeof power);
        for (int a = 0; a < b->cfg.ants; a++) {
            memset(one, 0, sizeof one);
            for (int c = 0; c < AVATAR_START_TONES; c++) {
                const int k = c < 432 ? c - 432 : c - 431;
                const c16 v = bins[a][(k + 1 + w) & (N - 1)]; /* its grid is one step above the burst's centre */
                /* I and Q change places on the way in and out: the transform back */
                one[k & (N - 1)] = phy->start[c] > 0 ? (c16){ v.q, v.i } : (c16){ avatar_wrap(-v.q), avatar_wrap(-v.i) };
            }
            avatar_fft(one, cir, N);
            for (int k = 0; k < N; k++) power[k] += (uint32_t)((cir[k].i * cir[k].i + cir[k].q * cir[k].q) >> 4);
        }
        int top = 0;
        uint64_t all = 0;
        for (int k = 0; k < N; k++) {
            all += power[k];
            if (power[k] > power[top]) top = k;
        }
        if (best >= 0 && power[top] <= l->peak) continue;
        l->peak = power[top], l->mean = (uint32_t)(all >> 10), best_w = w;
        /* the first path: the earliest within 192 samples that is at most 12 dB down */
        best = top;
        for (int k = 1; k <= 192; k++) {
            const uint32_t v = power[(top - k) & (N - 1)];
            if (v >= l->peak >> 4 && v >= 16u * l->mean) best = top - k;
        }
    }
    if (l->peak < 16u * (l->mean ? l->mean : 1u)) return -1;
    l->start = f->at - SKIP + (best < 0 ? best + N : best);
    l->step = step + best_w * (1 << 22);
    begin(b);
    return 0;
}

void avatar_lock_at(avatar_burst *b, const avatar_ci16 *const *x, int n, int start) {
    uint64_t most = 1;
    const int from = start + AVATAR_START + b->cfg.first * AVATAR_SYM;
    for (int a = 0; a < b->cfg.ants; a++) {
        uint64_t p = 0;
        for (int k = from; k < from + AVATAR_SYM && k < n; k++) p += (uint64_t)(x[a][k].i * x[a][k].i) + (uint64_t)(x[a][k].q * x[a][k].q);
        most = p / AVATAR_SYM > most ? p / AVATAR_SYM : most;
    }
    memset(&b->lock, 0, sizeof b->lock);
    b->lock.up = scale_of((uint32_t)most);
    b->lock.start = start;
    begin(b);
}

/* ---- 3. a symbol's tones ---- */

void avatar_row_next(avatar_burst *b, int r, avatar_row_plan *p) {
    const int window = b->lock.start + AVATAR_START + AVATAR_CP - AVATAR_EARLY + r * AVATAR_SYM + (b->late >> 16);
    if (r) b->phase += (uint32_t)b->step * (uint32_t)(window - b->window);
    p->window = b->window = window;
    avatar_turns_make(&p->carrier, b->phase, (uint32_t)b->step, AVATAR_FFT);
    /* e^(-j 2 pi K D / 2048), counted from K = -864 */
    const uint32_t tone = (uint32_t)-(((AVATAR_CENTRE << 16) + (b->late & 0xffff)) * 32);
    avatar_turns_make(&p->delay, tone * (uint32_t)-864, tone, AVATAR_TONES + 1);
    b->late += b->rate >> 8;
}

void avatar_row(avatar_burst *b, const avatar_ci16 *const *x, int n, int r) {
    enum { N = AVATAR_FFT };
    avatar_row_plan p;
    avatar_row_next(b, r, &p);
    c16 v[N], bins[N];
    for (int a = 0; a < b->cfg.ants; a++) {
        for (int k = 0; k < N; k++) v[k] = avatar_mulc(sample(&b->lock, x[a], a, n, p.window + k), avatar_turns_at(&p.carrier, k));
        avatar_fft(v, bins, N);
        for (int i = 0; i < AVATAR_TONES; i++) {
            const int k = avatar_carrier(i);
            b->row[a][r][i] = avatar_mulc(bins[k & (N - 1)], avatar_turns_at(&p.delay, k + 864));
        }
    }
}

static c16 signed_by(c16 v, int s) { return s > 0 ? v : (c16){ avatar_wrap(-v.i), avatar_wrap(-v.q) }; }
static c16 times8(c16 v) { return (c16){ (int16_t)(avatar_clip(v.i, 4095) * 8), (int16_t)(avatar_clip(v.q, 4095) * 8) }; }
static uint64_t size2(int64_t i, int64_t q) { return (uint64_t)(i * i) + (uint64_t)(q * q); }

/* Neighbours that come from the same port go alike if the signs are right */
void avatar_layout(avatar_burst *b) {
    const avatar_phy *phy = avatar_phy_get();
    avatar_ci32 sum[3] = { { 0, 0 }, { 0, 0 }, { 0, 0 } }; /* one port; port 0, port 1 of two */
    for (int ports = 1; ports <= 2; ports++) {
        for (int a = 0; a < b->cfg.ants; a++) {
            for (int r = b->cfg.first + 1; r < b->cfg.first + AVATAR_SEEN; r++) {
                const uint16_t *at = phy->pilot_place[ports - 1][ports == 2 ? r / 2 % 3 : r % 3];
                const int8_t *s = phy->pilot_sign[ports - 1][r];
                for (int m = ports; m < AVATAR_PILOTS; m++) {
                    const c16 v = avatar_mulc(times8(b->row[a][r][at[m]]), times8(b->row[a][r][at[m - ports]]));
                    avatar_ci32 *to = &sum[ports == 1 ? 0 : 1 + avatar_pilot_port(r, m)];
                    const int same = s[m] == s[m - ports];
                    to->i += same ? v.i : -v.i, to->q += same ? v.q : -v.q;
                }
            }
        }
    }
    const uint64_t one = size2(sum[0].i, sum[0].q), p0 = size2(sum[1].i, sum[1].q), p1 = size2(sum[2].i, sum[2].q);
    b->ports = b->cfg.ports ? b->cfg.ports : p0 + p1 > one / 2 ? 2 : 1; /* each port has half of the pairs */
    b->off = b->ports == 1 || p1 < p0 / 64 ? 2 : p0 < p1 / 64 ? 1 : 0;
}

/* ---- 4. pilots, and what they tell ---- */

void avatar_pilots(avatar_burst *b, int r) {
    const avatar_phy *phy = avatar_phy_get();
    const uint16_t *at = phy->pilot_place[b->ports - 1][b->ports == 2 ? r / 2 % 3 : r % 3];
    for (int a = 0; a < b->cfg.ants; a++) {
        for (int m = 0; m < AVATAR_PILOTS; m++) b->pilot[a][r][m] = signed_by(b->row[a][r][at[m]], phy->pilot_sign[b->ports - 1][r][m]);
    }
}

int avatar_follow_lag(const avatar_burst *b) { return 3 * b->ports; }

void avatar_follow_sums(const avatar_burst *b, int r, avatar_ci32 half[2]) {
    const int lag = avatar_follow_lag(b);
    memset(half, 0, 2 * sizeof *half);
    for (int a = 0; a < b->cfg.ants; a++) {
        for (int m = 0; m < AVATAR_PILOTS; m++) {
            const c16 v = avatar_mulc(times8(b->pilot[a][r][m]), times8(b->pilot[a][r - lag][m]));
            half[m >= AVATAR_PILOTS / 2].i += v.i, half[m >= AVATAR_PILOTS / 2].q += v.q;
        }
    }
}

void avatar_follow_by(avatar_burst *b, const avatar_ci32 half[2]) {
    const int lag = avatar_follow_lag(b), slow = b->ports == 2 ? 4 : 3; /* 1/8 or 1/16 of what is seen */
    const int32_t turned = (int32_t)avatar_angle((int64_t)half[0].i + half[1].i, (int64_t)half[0].q + half[1].q);
    const int32_t tilt = (int32_t)(avatar_angle(half[1].i, half[1].q) - avatar_angle(half[0].i, half[0].q));
    b->step += turned / (lag * AVATAR_SYM * (1 << slow));
    /* the halves are 864 carriers apart: later by d samples tilts them by -864 d / 2048 circles. In 2^-24 samples a symbol */
    b->rate -= (int32_t)((int64_t)tilt * 2048 / (864 * 256 * lag * (1 << slow)));
}

void avatar_follow(avatar_burst *b, int r) {
    avatar_ci32 half[2];
    if (r < avatar_follow_lag(b) || !b->cfg.follow) return;
    avatar_follow_sums(b, r, half);
    avatar_follow_by(b, half);
}

/* ---- 5. the channel ---- */

/* The pilots of all symbols of the window on their places of the grid. A place is seen three times, or once and counts three times */
static void grid(const avatar_burst *b, int port, int a, int r, c16 *g) {
    const int per = b->ports, w = b->cfg.wide ? 9 : 3, low = b->cfg.first / per, all = (b->cfg.end ? b->cfg.end : AVATAR_SYMBOLS) / per;
    int first = r / per - w / 2;
    first = first < low ? low : first > all - w ? all - w : first;
    /* 9 pairs are 3 times a pair's place for either symbol of it; 9 symbols are 3 times a symbol's */
    const int times = b->cfg.wide ? 1 : 3;
    memset(g, 0, AVATAR_GRID * sizeof *g);
    for (int s = first * per; s < (first + w) * per; s++) {
        const int at = avatar_grid_first(per, s);
        for (int m = 0; m < AVATAR_PILOTS; m++) {
            if (per == 2 && avatar_pilot_port(s, m) != port) continue;
            const c16 v = b->pilot[a][s][m];
            g[at + 3 * m].i = avatar_wrap(g[at + 3 * m].i + times * v.i), g[at + 3 * m].q = avatar_wrap(g[at + 3 * m].q + times * v.q);
        }
    }
}

void avatar_channel(avatar_burst *b, int r) {
    c16 g[AVATAR_GRID];
    for (int port = 0; port < b->ports; port++) {
        for (int a = 0; a < b->cfg.ants; a++) {
            c16 *h = b->h[port][a];
            if (b->off >> port & 1) {
                memset(h, 0, sizeof b->h[port][a]);
                continue;
            }
            grid(b, port, a, r, g);
            for (int i = 0; i < AVATAR_TONES; i++) {
                const int16_t *w = avatar_fir[avatar_fir_row[i]];
                const c16 *from = g + avatar_fir_first[i];
                int32_t re = 0, im = 0;
                for (int k = 0; k < AVATAR_FIR_TAPS; k++) {
                    const c16 v = avatar_mulc(from[k], (c16){ w[k], 0 });
                    re += v.i, im += v.q;
                }
                /* 13 products rounded down are 6.5 too little */
                h[i] = (c16){ (int16_t)(avatar_clip(avatar_wrap(re + 6), 8191) * 4), (int16_t)(avatar_clip(avatar_wrap(im + 6), 8191) * 4) };
            }
        }
    }
}

/* The channel at symbol r's pilot m, on the pilots' scale times 12 */
static c16 at_pilot(const avatar_burst *b, int a, int r, int m) {
    const avatar_phy *phy = avatar_phy_get();
    return b->h[b->ports == 2 ? avatar_pilot_port(r, m) : 0][a][phy->pilot_place[b->ports - 1][b->ports == 2 ? r / 2 % 3 : r % 3][m]];
}

void avatar_weigh(avatar_burst *b, int r) {
    uint64_t left[AVATAR_ANTS], heard[AVATAR_ANTS], most = 0, least = UINT64_MAX;
    for (int a = 0; a < b->cfg.ants; a++) {
        left[a] = heard[a] = 0;
        for (int m = 0; m < AVATAR_PILOTS; m++) {
            const c16 h = at_pilot(b, a, r, m), p = b->pilot[a][r][m];
            const int32_t hi = h.i >> 2, hq = h.q >> 2, di = 3 * p.i - hi, dq = 3 * p.q - hq;
            left[a] += (uint64_t)((int64_t)di * di + (int64_t)dq * dq), heard[a] += (uint64_t)((int64_t)hi * hi + (int64_t)hq * hq);
        }
        b->signal += heard[a], b->noise += left[a];
        most = heard[a] > most ? heard[a] : most;
    }
    if (!b->cfg.weigh || b->cfg.ants == 1) return;
    for (int a = 0; a < b->cfg.ants; a++) if (heard[a] >= most / 16 && left[a] < least) least = left[a];
    for (int a = 0; a < b->cfg.ants; a++) {
        const uint64_t w = left[a] <= least ? 32768 : (least << 15) / left[a];
        b->weight[a] = (int32_t)(w > 32767 ? 32768 : w);
    }
}

/* ---- 6. equalise ---- */

/* How symbol r as a whole is turned from the channel */
avatar_ci32 avatar_phase_sum(const avatar_burst *b, int r) {
    avatar_ci32 sum = { 0, 0 };
    for (int a = 0; a < b->cfg.ants; a++) {
        const c16 w = { (int16_t)(b->weight[a] > 32767 ? 32767 : b->weight[a]), 0 };
        for (int m = 0; m < AVATAR_PILOTS; m++) {
            const c16 v = avatar_mulc(times8(b->pilot[a][r][m]), avatar_mulc(at_pilot(b, a, r, m), w));
            sum.i += v.i, sum.q += v.q;
        }
    }
    return sum;
}
static c16 common_phase(const avatar_burst *b, int r) {
    if (!b->cfg.common) return (c16){ 32767, 0 };
    const avatar_ci32 sum = avatar_phase_sum(b, r);
    return avatar_unit(avatar_angle(sum.i, sum.q));
}

static c16 plus(c16 a, c16 b) { return (c16){ avatar_clip(a.i + b.i, 32767), avatar_clip(a.q + b.q, 32767) }; }
static c16 less(c16 a, c16 b) { return (c16){ avatar_clip(a.i - b.i, 32767), avatar_clip(a.q - b.q, 32767) }; }

void avatar_equalise(avatar_burst *b, int r) {
    const avatar_phy *phy = avatar_phy_get();
    const int per = b->ports, k = (r - AVATAR_HEAD) % AVATAR_BLOCK_SYMS;
    const uint16_t *at = phy->data_place[per - 1][per == 2 ? r / 2 % 3 : r % 3];
    c16 turn[2];
    for (int s = 0; s < per; s++) turn[s] = common_phase(b, r + s);
    for (int d = 0; d < AVATAR_DATA; d++) {
        c16 z[2] = { { 0, 0 }, { 0, 0 } };
        int32_t gain = 0;
        for (int a = 0; a < b->cfg.ants; a++) {
            c16 y[2], h[2], half[2];
            for (int p = 0; p < per; p++) {
                h[p] = b->h[p][a][at[d]];
                half[p] = (c16){ (int16_t)(h[p].i >> 2), (int16_t)(h[p].q >> 2) };
                if (b->weight[a] < 32768) h[p] = avatar_mulc(h[p], (c16){ (int16_t)b->weight[a], 0 });
                y[p] = signed_by(b->row[a][r + p][at[d]], phy->sign[r + p][at[d]]);
                gain += avatar_mulc(h[p], half[p]).i;
            }
            if (per == 1) {
                z[0] = plus(z[0], avatar_mulc(y[0], h[0]));
                continue;
            }
            /* the odd symbol's phase must be right before the two are added */
            y[0] = avatar_mulc(y[0], turn[0]), y[1] = avatar_mulc(y[1], turn[1]);
            z[0] = plus(z[0], plus(avatar_mulc(y[0], h[0]), avatar_mulc(h[1], y[1])));
            z[1] = plus(z[1], less(avatar_mulc(y[0], h[1]), avatar_mulc(h[0], y[1])));
        }
        for (int s = 0; s < per; s++) {
            b->soft[k + s][d] = per == 1 ? avatar_mulc(z[0], turn[0]) : z[s];
            b->gain[k + s][d] = avatar_clip(gain, 32767);
        }
    }
}

/* ---- 7. soft bits ---- */

void avatar_word_soft(const avatar_burst *b, avatar_mod m, int word, int16_t llr[AVATAR_CODE_N]) {
    const avatar_phy *phy = avatar_phy_get();
    const int bits = avatar_mod_bits(m), limit = b->cfg.limit ? b->cfg.limit : 32767;
    /* Q15 / 3: the borders between the points, 2 / sqrt(10); 4 / sqrt(42) and half that */
    const int32_t border = m == AVATAR_QAM16 ? 6908 : 6742, inner = 3371;
    for (int i = 0; i < AVATAR_CODE_N; i++) {
        const avatar_at at = avatar_bit_at(m, word, i);
        int32_t v = 0;
        for (int copy = 0; copy < (m == AVATAR_BPSK2 ? 2 : 1); copy++) {
            const int s = at.tone / AVATAR_DATA, d = at.tone % AVATAR_DATA + copy * (AVATAR_DATA / 2);
            const c16 z = b->soft[s][d];
            const int32_t g = b->gain[s][d], one = bits == 1 || at.bit < bits / 2 ? -z.i : z.q, off = ((g * border) >> 15) - abs(one);
            switch (bits == 1 ? 0 : at.bit % (bits / 2)) {
            case 0: v += one; break;
            case 1: v += off; break;
            default: v += ((g * inner) >> 15) - abs(off); break;
            }
        }
        llr[phy->order[i % 768] + i / 768 * 768] = avatar_clip(v, limit);
    }
}

/* Zeros satisfy the checks of the plain code, so a block of them must not be asked */
static int silent(const avatar_burst *b) {
    int heard = 0;
    for (int s = 0; s < AVATAR_BLOCK_SYMS; s++) for (int d = 0; d < AVATAR_DATA; d++) heard += b->soft[s][d].i || b->soft[s][d].q;
    return heard < AVATAR_BLOCK_TONES / 2;
}

avatar_mod avatar_find_mod(const avatar_burst *b, int *failing) {
    int16_t llr[AVATAR_CODE_N];
    uint8_t bits[AVATAR_CODE_N];
    int best = 0, least = INT32_MAX;
    for (int m = 0; m < AVATAR_MODS; m++) {
        int sum = 0;
        for (int w = 0; w < 4; w++) {
            avatar_word_soft(b, (avatar_mod)m, w, llr);
            for (int i = 0; i < AVATAR_CODE_N; i++) bits[i] = llr[i] < 0;
            sum += avatar_code_failing(bits);
        }
        if (sum < least) least = sum, best = m;
    }
    if (failing) *failing = least;
    return (avatar_mod)best;
}

/* ---- 8. code words ---- */

void avatar_decode(avatar_burst *b, int block, avatar_mod m) {
    const avatar_phy *phy = avatar_phy_get();
    avatar_block *o = &b->block[block];
    int16_t llr[AVATAR_CODE_N];
    uint8_t bits[AVATAR_CODE_N];
    int turned = 0;
    memset(o, 0, sizeof *o);
    o->found = m;
    o->words = avatar_mod_words(m);
    if (silent(b)) return;
    for (int w = 0; w < o->words; w++) {
        avatar_word_soft(b, m, w, llr);
        for (int i = 0; i < AVATAR_CODE_N; i++) bits[i] = llr[i] < 0;
        o->failing += avatar_code_failing(bits);
        if (!avatar_code_decode(llr, b->cfg.passes, bits, &turned)) o->good |= 1ull << w, o->turned += turned;
        for (int i = 0; i < AVATAR_CODE_K; i++) {
            o->data[w * AVATAR_WORD_BYTES + i / 8] |= (uint8_t)((bits[i] ^ avatar_scramble_bit(phy, w, i)) << (7 - i % 8));
        }
    }
}

/* Stages 5 and 6 of a block */
static void block_soft(avatar_burst *b, int block) {
    for (int k = 0; k < AVATAR_BLOCK_SYMS; k += b->ports) {
        const int r = AVATAR_HEAD + block * AVATAR_BLOCK_SYMS + k;
        avatar_channel(b, r);
        avatar_weigh(b, r);
        avatar_equalise(b, r);
    }
}
static int whole(const avatar_block *o) { return o->words && o->good == ~0ull >> (64 - o->words); }

int avatar_receive(avatar_burst *b, const avatar_config *cfg, const avatar_ci16 *const *x, int n, const avatar_found *f) {
    b->cfg = *cfg;
    if (avatar_lock_on(b, x, n, f)) return -1;
    return avatar_receive_locked(b, x, n);
}

int avatar_receive_locked(avatar_burst *b, const avatar_ci16 *const *x, int n) {
    const int seen = b->cfg.first + AVATAR_SEEN;
    int good = 0, mod = b->cfg.mod;
    for (int r = 0; r < seen; r++) avatar_row(b, x, n, r);
    avatar_layout(b);
    for (int r = 0; r < seen; r++) avatar_pilots(b, r), avatar_follow(b, r);
    for (int r = seen; r < AVATAR_SYMBOLS; r++) avatar_row(b, x, n, r), avatar_pilots(b, r), avatar_follow(b, r);
    /* A symbol's channel needs no more than the 4 symbols (two ports: 9) after it: with a DSP these run behind the rows */
    for (int block = 0; block < AVATAR_BLOCKS; block++) {
        avatar_block *o = &b->block[block];
        block_soft(b, block);
        /* it is the same in all blocks, but one may have been lost to a fade */
        if (b->cfg.mod < 0 && (mod < 0 || (block > 0 && !b->block[block - 1].good))) mod = (int)avatar_find_mod(b, NULL);
        avatar_decode(b, block, (avatar_mod)mod);
        if (b->cfg.wide && b->cfg.again && !whole(o)) {
            const avatar_block first = *o;
            const uint64_t signal = b->signal, noise = b->noise;
            b->cfg.wide = 0;
            block_soft(b, block);
            if (b->cfg.mod < 0 && !first.good) mod = (int)avatar_find_mod(b, NULL);
            avatar_decode(b, block, (avatar_mod)mod);
            b->cfg.wide = 1;
            b->signal = signal, b->noise = noise;
            for (int w = 0; w < first.words && first.found == o->found; w++) {
                if (first.good >> w & 1u) memcpy(o->data + w * AVATAR_WORD_BYTES, first.data + w * AVATAR_WORD_BYTES, AVATAR_WORD_BYTES);
            }
            if (first.found == o->found) o->good |= first.good, o->turned += first.turned, o->failing = first.failing;
        }
        for (int w = 0; w < o->words; w++) good += (int)(o->good >> w & 1u);
    }
    return good;
}
