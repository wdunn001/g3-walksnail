/*
 * sitl_vtx.c: a virtual Walksnail Avatar video transmitter (sitl.h): an H.265 stream, OSD screens and status in blocks, four blocks a burst. The numbers in
 * brackets are sections of docs/avatar/PROTOCOL.md. The waveform itself is sim_send() of ../avatar_sim.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "sitl.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- the video ---- */

int sitl_nals(const uint8_t *p, size_t n, sitl_nal *out, int max) {
    int k = 0;
    size_t body = 0;
    for (size_t i = 0;; i++) {
        const int code = i + 3 <= n && !p[i] && !p[i + 1] && p[i + 2] == 1;
        if ((code || i >= n) && k) {
            size_t end = i < n ? i : n;
            while (end > body && !p[end - 1]) end--; /* the next start code's zeros */
            uint64_t h = 1469598103934665603ull;
            for (size_t j = body; j < end; j++) h = (h ^ p[j]) * 1099511628211ull;
            out[k - 1].hash = h, out[k - 1].len = end - out[k - 1].at;
        }
        if (i >= n) return k;
        if (!code) continue;
        if (k == max) return -1;
        out[k++] = (sitl_nal){ .at = i && !p[i - 1] ? i - 1 : i };
        body = i + 3;
        i += 2;
    }
}

static int nal_type(const sitl_video *v, const sitl_nal *n) {
    const uint8_t *p = v->bytes + n->at;
    return p[p[2] == 1 ? 3 : 4] >> 1 & 63;
}

int sitl_video_load(sitl_video *v, const char *name) {
    memset(v, 0, sizeof *v);
    FILE *f = fopen(name, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    v->len = (size_t)ftell(f);
    rewind(f);
    v->bytes = malloc(v->len + 1);
    if (!v->bytes || fread(v->bytes, 1, v->len, f) != v->len) return fclose(f), -1;
    fclose(f);
    const int max = 1 << 20;
    v->nal = malloc((size_t)max * sizeof *v->nal);
    v->nals = sitl_nals(v->bytes, v->len, v->nal, max);
    if (v->nals <= 0) return -1;
    v->picture_end = calloc((size_t)v->nals + 1, sizeof *v->picture_end);
    v->picture_nals = calloc((size_t)v->nals + 1, sizeof *v->picture_nals);
    v->key = calloc((size_t)v->nals + 1, 1);
    int has = 0; /* the picture so far has a slice */
    for (int i = 0; i < v->nals; i++) {
        const int type = nal_type(v, &v->nal[i]), slice = type < 32;
        const uint8_t *p = v->bytes + v->nal[i].at;
        const int first = slice && p[(p[2] == 1 ? 3 : 4) + 2] >> 7;
        if (has && (first || (!slice && type != 40))) v->pictures++, has = 0;
        v->nal[i].picture = v->pictures;
        v->picture_nals[v->pictures]++;
        v->picture_end[v->pictures] = i + 1 < v->nals ? v->nal[i + 1].at : v->len;
        v->key[v->pictures] |= type >= 16 && type <= 21;
        has |= slice;
    }
    v->pictures += has;
    return v->pictures && v->key[0] ? 0 : -1;
}

/* ---- blocks ---- */

void sitl_block(uint8_t *out, int words, uint8_t seq, const uint8_t *user, size_t un, const uint8_t *video, size_t vn) {
    uint8_t pay[24 * 280] = { 0 };
    if (un) memcpy(pay, user, un);
    if (vn) memcpy(pay + un, video, vn);
    const uint32_t u = (uint32_t)un * 32;
    const uint8_t head[8] = { seq, (uint8_t)(vn >> 8), (uint8_t)vn, (uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u, 0x5a };
    for (int k = 0; k < words / 2; k++) memcpy(out + 288 * k, head, 8), memcpy(out + 288 * k + 8, pay + 280 * k, 280);
}

/* A message of the user area (10.3) */
static void say(sitl_vtx *x, const uint8_t *p, size_t n) {
    uint8_t *to = x->user + x->user_n, sum5 = 0;
    if (x->user_n + n + 8 > sizeof x->user) return;
    const uint8_t h[5] = { 0xff, 0x5a, 0x0f, (uint8_t)n, (uint8_t)(n >> 8) };
    uint32_t sum = 0;
    for (int i = 0; i < 5; i++) sum5 = (uint8_t)(sum5 + h[i]);
    for (size_t i = 0; i < n; i++) sum += p[i];
    memcpy(to, h, 5), to[5] = sum5, memcpy(to + 6, p, n), to[6 + n] = (uint8_t)sum, to[7 + n] = (uint8_t)(sum >> 8);
    x->user_n += n + 8;
}
static void le32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> 8 * i); }
static void be(uint8_t *p, uint32_t v, int n) { for (int i = 0; i < n; i++) p[i] = (uint8_t)(v >> 8 * (n - 1 - i)); }

static void say_link(sitl_vtx *x, int state) {
    uint8_t m[29] = { 1, (uint8_t)x->number, (uint8_t)state, 0x19, 0, 0xc3, 0xd4, 0x1d, 0, 0xa1, 0xb2 };
    say(x, m, sizeof m);
}

static void say_status(sitl_vtx *x, const sitl_cfg *c, double now) {
    uint8_t m[41] = { 4 };
    le32(m + 9, 1280), le32(m + 13, 720), le32(m + 17, (uint32_t)c->fps), le32(m + 37, (uint32_t)x->number);
    say(x, m, sizeof m);
    uint8_t s[15 + 60] = { 0x20, 0x0e, 0xff, 0x5a, 0 };
    s[15] = 0xfe;
    be(s + 16, (uint32_t)((16.4 - now * 0.01) * 1023 / 18.162), 2), be(s + 18, 230, 2);
    s[15 + 13] = now > 1;
    be(s + 15 + 33, (uint32_t)c->vtx_khz + 2500, 4), be(s + 15 + 37, (uint32_t)c->vtx_khz, 4);
    say(x, s, sizeof s);
}

/* A whole screen (10.5), as an MSP frame in pieces of 172 bytes */
static size_t text(uint8_t *to, walk_osd_screen *s, int row, int col, const char *t) {
    const size_t n = strlen(t);
    to[0] = (uint8_t)(n + 4), to[1] = (uint8_t)row, to[2] = (uint8_t)col, to[3] = 0;
    memcpy(to + 4, t, n);
    memcpy(&s->cell[row][col], t, n);
    return n + 4;
}
static void say_osd(sitl_vtx *x, const sitl_cfg *c, double now) {
    static const char *const mods[] = { "BPSK/2", "BPSK", "QPSK", "16QAM", "64QAM" };
    walk_osd_screen *s = &x->osd[x->screens % 64];
    x->osd_at[x->screens % 64] = now;
    memset(s, 0, sizeof *s);
    uint8_t f[600] = { '$', 'X', '>', 0, 182, 0 }, *p = f + 8;
    char t[40];
    size_t n = 0;
    p[n++] = 53, p[n++] = (uint8_t)x->screens, p[n++] = 0;
    snprintf(t, sizeof t, "SITL %d MHZ", (int)(c->vtx_khz / 1000));
    n += text(p + n, s, 1, 2, t);
    snprintf(t, sizeof t, "%s", mods[(int)c->mod]);
    n += text(p + n, s, 1, 44, t);
    snprintf(t, sizeof t, "%5.2fV", 16.4 - now * 0.01);
    n += text(p + n, s, 18, 2, t);
    snprintf(t, sizeof t, "%02d:%02d.%d", (int)now / 60, (int)now % 60, (int)(now * 10) % 10);
    n += text(p + n, s, 18, 43, t);
    n += text(p + n, s, 10, 25, "-+-");
    f[6] = (uint8_t)n, f[7] = (uint8_t)(n >> 8);
    uint8_t crc = 0;
    for (size_t i = 3; i < 8 + n; i++) {
        crc ^= f[i];
        for (int k = 0; k < 8; k++) crc = (uint8_t)(crc << 1 ^ (crc & 0x80 ? 0xd5 : 0));
    }
    f[8 + n] = crc;
    for (size_t at = 0; at < n + 9; at += 172) {
        uint8_t m[15 + 172] = { 0x20, 0x42, 0xff, 0x5a, 0 };
        const size_t k = n + 9 - at < 172 ? n + 9 - at : 172;
        memcpy(m + 15, f + at, k);
        say(x, m, 15 + k);
    }
    x->screens++;
}

/* ---- bursts ---- */

void sitl_vtx_init(sitl_vtx *x, const sitl_video *v, uint64_t seed) {
    memset(x, 0, sizeof *x);
    x->v = v;
    x->rng.s = seed;
    x->seq = 24;
    x->silent_since = -1;
    x->camera = -1;
}

void sitl_vtx_burst(sitl_vtx *x, const sitl_cfg *c, double now, sitl_burst *out) {
    const int number = x->number++;
    memset(out, 0, sizeof *out);
    out->number = number;
    out->b.ports = (int)c->ports;
    if (c->calls > 0) {
        /* called again after it had given up: it answers anew */
        if (x->silent_since >= 0 && now * SITL_HZ / SITL_PERIOD - x->silent_since > 350) x->answers = 0, x->anew = 1;
        x->silent_since = -1;
    } else if (x->silent_since < 0) x->silent_since = (int)(now * SITL_HZ / SITL_PERIOD);
    /* without calls it repeats, and after 2.5 s it is silent (1) */
    if (x->silent_since >= 0 && now * SITL_HZ / SITL_PERIOD - x->silent_since > 349) return;
    out->on = sim_uniform(&x->rng) >= c->lose;
    const int missed = x->silent_since >= 0 || sim_uniform(&x->rng) < c->deaf;
    if (missed && x->lasts == AVATAR_BLOCKS) { /* the last four blocks, in another order (10.2) */
        int order[AVATAR_BLOCKS] = { 0, 1, 2, 3 };
        for (int k = 3; k > 0; k--) { const int j = (int)(sim_uniform(&x->rng) * (k + 1)), t = order[k]; order[k] = order[j], order[j] = t; }
        out->again = 1, out->b.mod = x->last[0].mod, out->words = x->last[0].words;
        for (int k = 0; k < AVATAR_BLOCKS; k++) memcpy(out->b.data[k], x->last[order[k]].data, AVATAR_BLOCK_BYTES_MAX);
        return;
    }
    const int answering = x->answers < (int)c->answers;
    const avatar_mod mod = answering ? (x->answers < (int)c->answers * 2 / 3 ? AVATAR_BPSK2 : AVATAR_BPSK) : (avatar_mod)c->mod;
    const int words = avatar_mod_words(mod);
    const size_t room = (size_t)words * 140;
    out->b.mod = mod, out->words = words;
    if (answering) {
        x->answers++;
        x->user_n = 4;
        say_link(x, mod == AVATAR_BPSK2 ? 2 : 3);
    } else {
        /* what the camera has made until now */
        if (x->camera < 0) x->camera = now;
        const double pictures = floor((now - x->camera) * c->fps) + 1;
        const uint64_t whole = (uint64_t)(pictures / x->v->pictures);
        const int part = (int)(pictures - (double)whole * x->v->pictures);
        x->due = whole * x->v->len + (part ? x->v->picture_end[part - 1] : 0);
        if (x->anew) { /* what was made in the silence is gone: it goes on with the next key picture (our choice; what a real one does is not known) */
            int at = part;
            uint64_t round = whole;
            while (at < x->v->pictures && !x->v->key[at]) at++;
            if (at == x->v->pictures) at = 0, round++;
            x->sent = round * x->v->len + (at ? x->v->picture_end[at - 1] : 0);
            x->anew = 0;
        }
        if (c->empty14 > 0 && number % 14 == 13) { /* nothing in it, and the last number once more (15) */
            out->empty = 1;
            for (int k = 0; k < AVATAR_BLOCKS; k++) sitl_block(out->b.data[k], words, (uint8_t)(x->seq - 1), NULL, 0, NULL, 0);
            return; /* it is not among the last four that count */
        }
        x->user_n = x->user_n < 4 ? 4 : x->user_n;
        if (now >= x->said_due) say_link(x, 3), say_status(x, c, now), x->said_due = now + 0.2;
        if (c->osd > 0 && now >= x->osd_due) say_osd(x, c, now), x->osd_due = now + 1 / c->osd;
    }
    for (int k = 0; k < AVATAR_BLOCKS; k++) {
        uint8_t *to = out->b.data[k];
        if (k == 3 && c->copy3 > 0) { memcpy(to, out->b.data[2], AVATAR_BLOCK_BYTES_MAX); break; }
        size_t un = 0, vn = 0;
        if (x->user_n > room) x->user_n = 0; /* BPSK in two copies has little room */
        uint8_t video[24 * 280];
        if (x->user_n > 4) {
            un = x->user_n;
            x->user[0] = (uint8_t)un, x->user[1] = (uint8_t)(un >> 8), x->user[2] = (uint8_t)(un - 4), x->user[3] = (uint8_t)((un - 4) >> 8);
        }
        if (!answering) {
            while (un + vn < room && x->sent < x->due) {
                const size_t at = (size_t)(x->sent % x->v->len);
                size_t n = room - un - vn;
                if (n > x->v->len - at) n = x->v->len - at;
                if (n > x->due - x->sent) n = (size_t)(x->due - x->sent);
                memcpy(video + vn, x->v->bytes + at, n);
                vn += n, x->sent += n;
            }
        }
        sitl_block(to, words, x->seq++, x->user, un, video, vn);
        if (un && !(answering && k < 3)) x->user_n = 0; /* an answer is in all four */
    }
    for (int k = 0; k < AVATAR_BLOCKS; k++) memcpy(x->last[k].data, out->b.data[k], AVATAR_BLOCK_BYTES_MAX), x->last[k].words = words, x->last[k].mod = mod;
    x->lasts = AVATAR_BLOCKS;
}
