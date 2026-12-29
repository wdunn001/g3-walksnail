/*
 * avatar_stream_test.c: blocks to pictures, OSD and telemetry (avatar_stream.h).
 *
 * avatar_stream_test FILE.h265: a real stream, cut into blocks as the VTX does.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_stream.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint8_t *all;
    size_t   len, units, keys, last, screens;
    size_t   at[4000];
    walk_osd_screen screen;
} seen;
static void on_unit(void *ctx, const uint8_t *au, size_t len, int key) {
    seen *s = ctx;
    assert(len);
    memcpy(s->all + s->len, au, len);
    s->at[s->units++] = s->len;
    s->len += len, s->keys += (size_t)key, s->last = len;
}
static void on_osd(void *ctx, const walk_osd_screen *o) { ((seen *)ctx)->screen = *o, ((seen *)ctx)->screens++; }
static seen g;
static walk_sink sink(void) {
    uint8_t *all = g.all ? g.all : malloc(8u << 20);
    memset(&g, 0, sizeof g);
    g.all = all;
    return (walk_sink){ .ctx = &g, .access_unit = on_unit, .osd = on_osd };
}

static uint32_t g_rnd = 1;
static uint32_t rnd(void) { return g_rnd = g_rnd * 1664525u + 1013904223u, g_rnd >> 8; }

/* A block as sent (10.1) */
static void block(uint8_t *out, int words, uint8_t seq, const uint8_t *user, size_t un, const uint8_t *video, size_t vn) {
    uint8_t pay[AVATAR_PAYLOAD_MAX] = { 0 };
    assert(un + vn <= (size_t)words * 140);
    if (un) memcpy(pay, user, un);
    if (vn) memcpy(pay + un, video, vn);
    for (int k = 0; k < words / 2; k++) {
        uint8_t *p = out + 288 * k;
        const uint32_t u = (uint32_t)un * 32;
        const uint8_t head[8] = { seq, (uint8_t)(vn >> 8), (uint8_t)vn, (uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u, 0x5a };
        memcpy(p, head, 8);
        memcpy(p + 8, pay + 280 * k, 280);
    }
}
#define ALL(words) ((words) == 64 ? ~0ull : (1ull << (words)) - 1)

/* A message (10.3) at `to`; returns its length */
static size_t say(uint8_t *to, const uint8_t *p, size_t n) {
    uint8_t h[6] = { 0xff, 0x5a, 0x0f, (uint8_t)n, (uint8_t)(n >> 8), 0 };
    uint32_t sum = 0;
    for (int i = 0; i < 5; i++) h[5] = (uint8_t)(h[5] + h[i]);
    for (size_t i = 0; i < n; i++) sum += p[i];
    memcpy(to, h, 6), memcpy(to + 6, p, n);
    to[6 + n] = (uint8_t)sum, to[7 + n] = (uint8_t)(sum >> 8);
    return n + 8;
}

/* ---- pictures ---- */
static size_t nal(uint8_t *to, int type, int first, int place, size_t n) {
    size_t k = 0;
    to[k++] = 0, to[k++] = 0, to[k++] = 0, to[k++] = 1;
    to[k++] = (uint8_t)(type << 1), to[k++] = 1;
    if (type < 32) { /* first, (no output of prior pictures,) parameter set 0, 8 bits of address */
        uint32_t v = first ? 1 : 0;
        int bits = 1;
        if (type >= 16) v <<= 1, bits++;
        v = v << 1 | 1, bits++;
        if (!first) v = v << 8 | (uint32_t)place, bits += 8;
        v = v << (16 - bits) | 1u;
        to[k++] = (uint8_t)(v >> 8), to[k++] = (uint8_t)v;
    }
    if (type == 40) { /* a hash of 5 bytes, and an end */
        const uint8_t sei[] = { 132, 6, 0, 0, 3, 1, 0x80, 9, 8, 0x80 };
        memcpy(to + k, sei, sizeof sei);
        return k + sizeof sei;
    }
    for (size_t i = 0; i < n; i++) to[k++] = (uint8_t)(1 + rnd() % 255);
    return k;
}
/* 720p as in 10.4: 12 slices of 20 units each */
static size_t picture(uint8_t *to, int key, size_t slice, size_t *slice_at) {
    size_t n = 0;
    if (key) n += nal(to + n, 32, 0, 0, 20), n += nal(to + n, 33, 0, 0, 40), n += nal(to + n, 34, 0, 0, 7);
    n += nal(to + n, 39, 0, 0, 12);
    for (int s = 0; s < 12; s++) {
        if (slice_at) slice_at[s] = n;
        n += nal(to + n, key ? 19 : 1, !s, 20 * s, slice);
    }
    return n + nal(to + n, 40, 0, 0, 0);
}

static void test_video(void) {
    static uint8_t v[1 << 20];
    size_t end[8], n = 0;
    for (int k = 0; k < 8; k++) end[k] = n += picture(v + n, k % 4 == 0, 300, NULL);
    for (size_t piece = 1; piece < 2000; piece = piece * 3 + 1) {
        walk_sink s = sink();
        avatar_video a;
        assert(!avatar_video_init(&a, &s));
        size_t given = 0;
        for (size_t at = 0; at < n; at += piece) {
            const size_t m = n - at < piece ? n - at : piece;
            avatar_video_push(&a, v + at, m);
            given += m;
            /* a picture goes out with its last byte, not with the next picture's first */
            size_t due = 0;
            while (due < 8 && end[due] <= given) due++;
            assert(g.units == due);
        }
        assert(g.units == 8 && g.keys == 2 && g.len == n && !memcmp(g.all, v, n) && a.units_hurt == 0);
        avatar_video_flush(&a);
        assert(g.units == 8);
        avatar_video_free(&a);
    }
    /* Begins with a key picture only */
    walk_sink s = sink();
    avatar_video a;
    assert(!avatar_video_init(&a, &s));
    avatar_video_push(&a, v + end[1] + 100, n - end[1] - 100);
    assert(g.units == 4 && g.keys == 1 && g.len == n - end[3] && !memcmp(g.all, v + end[3], g.len));
    avatar_video_free(&a);
}

static void test_video_loss(void) {
    static uint8_t v[1 << 18], want[1 << 18];
    size_t at[3][12], end[3], n = 0;
    for (int k = 0; k < 3; k++) {
        const size_t was = n;
        n += picture(v + n, !k, 200, at[k]);
        for (int i = 0; i < 12; i++) at[k][i] += was;
        end[k] = n;
    }
    /* Bytes from the middle of slice a of one picture to the middle of slice b of another are missing: what is whole stays, in its own picture */
    static const int k_cut[][4] = { { 1, 3, 1, 3 }, { 1, 0, 1, 1 }, { 1, 2, 1, 9 }, { 1, 10, 2, 0 }, { 1, 10, 2, 4 }, { 0, 5, 0, 5 }, { 1, 4, 2, 10 } };
    for (size_t c = 0; c < sizeof k_cut / sizeof k_cut[0]; c++) {
        const int *q = k_cut[c];
        const size_t from = at[q[0]][q[1]] + 50, to = at[q[2]][q[3]] + 90;
        walk_sink s = sink();
        avatar_video a;
        assert(!avatar_video_init(&a, &s));
        a.open = 1;
        avatar_video_push(&a, v, from);
        avatar_video_lost(&a);
        avatar_video_push(&a, v + to, n - to);
        avatar_video_flush(&a);
        size_t m = at[q[0]][q[1]];
        memcpy(want, v, m);
        const size_t on = q[3] < 11 ? at[q[2]][q[3] + 1] : end[q[2]];
        memcpy(want + m, v + on, n - on);
        m += n - on;
        assert(g.len == m && !memcmp(g.all, want, m));
        /* The last cut takes the first slices of one and the last ones of the other: nothing left tells them apart */
        assert(g.units == (q[1] == 4 ? 2 : 3) && a.units_hurt >= 1 && a.units_hurt <= 2);
        assert(g.keys == (q[0] ? 1 : 0));
        avatar_video_free(&a);
    }
    /* ... and one that is not whole is nothing to begin with */
    walk_sink s = sink();
    avatar_video a;
    assert(!avatar_video_init(&a, &s));
    avatar_video_push(&a, v, at[0][4] + 20);
    avatar_video_lost(&a);
    avatar_video_push(&a, v + at[0][6], n - at[0][6]);
    assert(g.units == 0 && a.units_dropped == 3);
    avatar_video_flush(&a);
    avatar_video_free(&a);
    /* Pictures of one slice each, and the second one's is cut: nothing is left of it, and so nothing goes out for it */
    size_t one[4] = { 0 };
    for (int k = 0; k < 3; k++) one[k + 1] = one[k] + nal(v + one[k], 1, 1, 0, 200);
    s = sink();
    assert(!avatar_video_init(&a, &s));
    a.open = 1;
    avatar_video_push(&a, v, one[1] + 50);
    avatar_video_lost(&a);
    avatar_video_push(&a, v + one[2], one[3] - one[2]);
    avatar_video_flush(&a);
    memcpy(want, v, one[1]);
    memcpy(want + one[1], v + one[2], one[3] - one[2]);
    assert(g.units == 2 && a.units == 2 && a.units_hurt == 1);
    assert(g.len == one[1] + one[3] - one[2] && !memcmp(g.all, want, g.len));
    /* ... and the same with nothing behind it */
    s = sink();
    avatar_video_free(&a);
    assert(!avatar_video_init(&a, &s));
    a.open = 1;
    avatar_video_push(&a, v, one[1] + 50);
    avatar_video_lost(&a);
    avatar_video_flush(&a);
    assert(g.units == 1 && g.len == one[1]);
    /* Garbage does no harm */
    for (int k = 0; k < 400000; k++) {
        const uint8_t b = (uint8_t)(rnd() % 7 ? rnd() % 4 : rnd());
        avatar_video_push(&a, &b, 1);
        if (rnd() % 5000 == 0) avatar_video_lost(&a);
    }
    avatar_video_flush(&a);
    avatar_video_free(&a);
}

/* ---- the OSD ---- */
static uint8_t crc(const uint8_t *p, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) for (int k = 7; k >= 0; k--) c = (uint8_t)(c << 1 ^ (((c >> 7) ^ (p[i] >> k & 1)) ? 0xd5 : 0));
    return c;
}
static size_t msp2(uint8_t *to, const uint8_t *p, size_t n) {
    const uint8_t h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)n, (uint8_t)(n >> 8) };
    memcpy(to, h, 8), memcpy(to + 8, p, n);
    to[8 + n] = crc(to + 3, 5 + n);
    return n + 9;
}
static size_t msp1(uint8_t *to, const uint8_t *p, size_t n) {
    const uint8_t h[5] = { '$', 'M', '>', (uint8_t)n, 182 };
    memcpy(to, h, 5), memcpy(to + 5, p, n);
    to[5 + n] = 0;
    for (size_t i = 3; i < 5 + n; i++) to[5 + n] ^= to[i];
    return n + 6;
}

static void test_osd(void) {
    avatar_osd o;
    uint8_t s[600];
    size_t n = 0;
    avatar_osd_init(&o);
    const uint8_t whole[] = { 53, 7, 0, 6, 2, 10, 1, 'H', 'I', 5, 19, 52, 0x40, 'X', 7, 19, 51, 2, 'a', 'b', 'c' };
    n += msp2(s + n, whole, sizeof whole);
    s[n++] = '$', s[n++] = 'X';                      /* a frame that was cut */
    n += msp2(s + n, whole, sizeof whole);
    int shown = 0;
    for (size_t i = 0; i < n; i++) shown += avatar_osd_push(&o, s + i, 1);
    assert(shown == 2 && o.screen.cell[2][10] == 'H' && o.screen.cell[2][11] == 'I' && o.screen.attr[2][11] == 1);
    assert(o.screen.cell[19][51] == 'a' && o.screen.cell[19][52] == 'b' && o.screen.attr[19][52] == 2);
    s[12]++;                                          /* damaged */
    assert(avatar_osd_push(&o, s, 30) == 0 && o.bad >= 1);
    avatar_osd_init(&o);
    n = 0;
    const uint8_t grid[] = { 5, 0, 1 }, clear[] = { 2 }, text[] = { 3, 0, 0, 1, 'V', 'O', 'L', 'T' }, draw[] = { 4 };
    n += msp1(s + n, grid, 3), n += msp1(s + n, clear, 1), n += msp1(s + n, text, 8);
    assert(avatar_osd_push(&o, s, n) == 0);
    n = msp1(s, draw, 1);
    assert(avatar_osd_push(&o, s, n) == 1);
    assert(o.screen.cell[1][1] == 'V' && o.screen.cell[1][4] == 'T' && o.screen.attr[1][1] == 1); /* 50 x 18 in the middle of 53 x 20 */
    for (int k = 0; k < 300000; k++) {
        static const char some[] = "$XM><5";
        const uint8_t b = rnd() % 3 ? (uint8_t)some[rnd() % 6] : (uint8_t)rnd();
        (void)avatar_osd_push(&o, &b, 1);
    }
}

/* No bytes fill the buffer: a frame is whole, or none, before that */
static void test_osd_room(void) {
    static struct { avatar_osd o; uint8_t after[64]; } g;
    static uint8_t body[AVATAR_MSP_MAX], frame[AVATAR_MSP_MAX + 9];
    size_t most = 0;
    memset(g.after, 0x77, sizeof g.after);
    for (int n = 0; n < 420; n++) {
        const int size = n < 300 ? n : n < 320 ? AVATAR_MSP_MAX - 10 + n - 300 : 5000 + 600 * (n - 320) + n % 7;
        /* a frame that says `size`, and never ends */
        avatar_osd_init(&g.o);
        const uint8_t v2[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)size, (uint8_t)(size >> 8) }, v1[5] = { '$', 'M', '>', (uint8_t)size, 182 };
        for (int k = 0; k < 9000; k++) {
            const uint8_t b = size % 2 ? (k < 8 ? v2[k] : 0) : k < 5 && size < 256 ? v1[k] : k < 8 ? v2[k] : (uint8_t)'$';
            (void)avatar_osd_push(&g.o, &b, 1);
            assert(g.o.len < sizeof g.o.buf);
            most = g.o.len > most ? g.o.len : most;
        }
    }
    assert(most == AVATAR_MSP_MAX + 8);
    /* the longest there is */
    avatar_osd_init(&g.o);
    body[0] = 53;
    assert(avatar_osd_push(&g.o, frame, msp2(frame, body, sizeof body)) == 1 && g.o.len == 0);
    for (size_t k = 0; k < sizeof g.after; k++) assert(g.after[k] == 0x77);
}

static void test_user(void) {
    walk_sink k = sink();
    static avatar_stream s;
    assert(!avatar_stream_init(&s, &k));
    uint8_t u[900] = { 0 }, b[4 * 288 * 2];
    size_t n = 4;
    uint8_t link[29] = { 1, 5, 3, 0x19, 1, 2, 3, 0x1d, 4, 5, 6 };
    uint8_t format[41] = { 4 };
    format[9] = 0x00, format[10] = 5, format[13] = 0xd0, format[14] = 2, format[17] = 60, format[37] = 9;
    uint8_t status[15 + 60] = { 0x20, 0x0e, 0xff, 0x5a, 0 };
    status[15] = 0xfe, status[16] = 893 >> 8, status[17] = 893 & 255, status[18] = 230 >> 8, status[19] = 230, status[15 + 13] = 1;
    status[15 + 37] = 0, status[15 + 38] = 0x59, status[15 + 39] = 0x55, status[15 + 40] = 0x68;
    n += say(u + n, link, sizeof link), n += say(u + n, format, sizeof format), n += say(u + n, status, sizeof status);
    /* an OSD frame in two pieces */
    const uint8_t whole[] = { 53, 7, 0, 6, 2, 10, 1, 'H', 'I' };
    uint8_t f[40], m[60] = { 0x20, 0x42, 0xff, 0x5a, 0 };
    const size_t fn = msp2(f, whole, sizeof whole);
    memcpy(m + 15, f, 7);
    n += say(u + n, m, 22);
    memcpy(m + 15, f + 7, fn - 7);
    n += say(u + n, m, 15 + fn - 7);
    block(b, 4, 200, u, n, NULL, 0);
    avatar_stream_block(&s, b, 4, 0xf);
    assert(s.said.messages == 5 && !s.said.bad && s.said.state == 3 && s.said.goggles == 0x19010203 && s.said.vtx == 0x1d040506);
    assert(s.said.width == 1280 && s.said.height == 720 && s.said.fps == 60 && s.said.video_count == 9);
    assert(s.said.battery_mv == 15854 && s.said.temperature == 332 && s.said.armed == 1 && s.said.standby == 0 && s.said.down_khz == 0x595568);
    assert(g.screens == 1 && g.screen.cell[2][10] == 'H');
    /* any one byte wrong: a message less, nothing worse */
    for (int i = 0; i < 2000; i++) {
        uint8_t v[900];
        memcpy(v, u, n);
        v[4 + rnd() % (n - 4)] ^= (uint8_t)(1 + rnd() % 255);
        s.said.messages = 0;
        block(b, 4, (uint8_t)(201 + i), v, n, NULL, 0);
        avatar_stream_block(&s, b, 4, 0xf);
        assert(s.said.messages >= 4);
    }
    avatar_stream_free(&s);
}

/* ---- blocks: a stream cut up, sent through trouble ---- */
static size_t cut(const uint8_t *v, size_t n, int words, uint8_t (*out)[6912], uint8_t first) {
    const size_t room = (size_t)words * 140;
    size_t k = 0;
    for (size_t at = 0; at < n; k++) {
        uint8_t user[64] = { 0 };
        const size_t un = k % 5 == 0 ? 40 : 0, m = n - at < room - un ? n - at : room - un;
        block(out[k], words, (uint8_t)(first + k), user, un, v + at, m);
        at += m;
    }
    return k;
}

static void test_order(const uint8_t *v, size_t n) {
    static uint8_t b[6000][6912];
    static avatar_stream s;
    for (int words = 16; words <= 48; words += 16) {
        const size_t all = cut(v, n, words, b, 250);
        assert(all < 6000);
        /* in order */
        walk_sink k = sink();
        assert(!avatar_stream_init(&s, &k));
        for (size_t i = 0; i < all; i++) avatar_stream_block(&s, b[i], words, ALL(words));
        avatar_stream_flush(&s);
        const size_t units = g.units;
        assert(g.len == n && !memcmp(g.all, v, n) && g.keys >= 1 && !s.unread && !s.given_up);
        avatar_stream_free(&s);
        /* each four in another order, each sent twice, and the first time not whole */
        k = sink();
        assert(!avatar_stream_init(&s, &k));
        for (size_t i = 0; i < all; i += 4) {
            for (int turn = 0; turn < 2; turn++) {
                for (size_t j = 0; j < 4; j++) {
                    const size_t at = i + (i ? (j ^ (size_t)(turn + 1)) : j);
                    if (at < all) avatar_stream_block(&s, b[at], words, turn ? ALL(words) & ~3ull : ALL(words) & ~(0xffull << 2 * (at % 6 + 1)));
                }
            }
        }
        avatar_stream_flush(&s);
        assert(g.len == n && !memcmp(g.all, v, n) && g.units == units && !s.given_up && !s.incomplete);
        avatar_stream_free(&s);
        /* one block in 40 never comes, and some say nothing: the pictures go on, and nothing is held up for long */
        k = sink();
        assert(!avatar_stream_init(&s, &k));
        size_t lost = 0;
        for (size_t i = 0; i < all; i++) {
            const int gone = i > 3 && rnd() % 40 == 0;
            lost += (size_t)gone;
            avatar_stream_block(&s, b[i], words, gone ? 0 : ALL(words));
            assert((uint8_t)(s.newest - s.next + 1) <= AVATAR_WAIT + 1);
        }
        avatar_stream_flush(&s);
        printf("%d words a block, %zu blocks: %zu pictures; %zu lost: %zu pictures, %u not whole\n", words, all, units, lost, g.units, s.video.units_hurt);
        assert(s.given_up <= lost && s.given_up + 1 >= lost); /* the last one nobody misses */
        assert(g.units + 2 * lost >= units && g.units <= units && s.video.units_hurt <= 2 * lost);
        avatar_stream_free(&s);
        if (all < 40) continue;
        /* The VTX begins anew with other numbers */
        k = sink();
        assert(!avatar_stream_init(&s, &k));
        const size_t half = all / 2;
        for (size_t i = 0; i < half; i++) avatar_stream_block(&s, b[i], words, ALL(words));
        const size_t before = g.units;
        cut(v, n, words, b, (uint8_t)(250 + half + 120));
        for (size_t i = 0; i < all; i++) avatar_stream_block(&s, b[i], words, ALL(words));
        avatar_stream_flush(&s);
        printf("  begun anew: %u resyncs, %zu + %zu pictures\n", s.resyncs, before, g.units - before);
        assert(s.resyncs == 1 && g.units >= before + units - 2 - (size_t)(units / 2));
        avatar_stream_free(&s);
    }
    /* Garbage with good sums of the code words cannot be: but a wrong header must do no harm */
    walk_sink k = sink();
    assert(!avatar_stream_init(&s, &k));
    static uint8_t junk[6912];
    for (int i = 0; i < 20000; i++) {
        for (size_t j = 0; j < sizeof junk; j += 1 + rnd() % 8) junk[j] = (uint8_t)rnd();
        for (int p = 0; p < 24; p++) if (rnd() % 8) memcpy(junk + 288 * p, junk, 8), junk[288 * p + 7] = 0x5a;
        avatar_stream_block(&s, junk, 4 << rnd() % 4, (uint64_t)rnd() << 24 | rnd());
    }
    avatar_stream_flush(&s);
    avatar_stream_free(&s);
}

/* Bytes are missing, but only before the picture's beginning: it is whole. A receiver comes into the middle of a stream each time it is switched on */
static void test_joined(void) {
    static uint8_t v[1 << 16];
    size_t at[12], end = picture(v, 1, 200, at);
    walk_sink k = sink();
    avatar_video a;
    assert(!avatar_video_init(&a, &k));
    avatar_video_lost(&a);
    avatar_video_push(&a, v, end);
    assert(g.units == 1 && g.keys == 1 && g.len == end && a.units_hurt == 0);
    /* the end of a picture is gone, and the next one is a key picture */
    const size_t second = picture(v + end, 1, 200, NULL);
    avatar_video_push(&a, v, at[5] + 9);
    avatar_video_lost(&a);
    avatar_video_push(&a, v + end, second);
    assert(g.units == 3 && g.keys == 2 && a.units_hurt == 1);
    avatar_video_free(&a);
    /* its first parameter set is gone too: not whole */
    k = sink();
    assert(!avatar_video_init(&a, &k));
    avatar_video_push(&a, v, 10);
    avatar_video_lost(&a);
    avatar_video_push(&a, v + 26, end - 26);
    assert(g.units == 0);
    avatar_video_free(&a);
}

/* Every 14th burst is empty and says the last number again, four times (docs/avatar/PROTOCOL.md, 15). If the block of that number was not read, it is still missing */
static void test_empty_burst(void) {
    static uint8_t v[1 << 18], b[400][6912], none[2304];
    static avatar_stream s;
    size_t n = 0;
    for (int k = 0; k < 12; k++) n += picture(v + n, k % 6 == 0, 900, NULL);
    const size_t all = cut(v, n, 16, b, 250);
    const uint8_t *data[4];
    const int words[4] = { 16, 16, 16, 16 };
    const uint64_t whole[4] = { 0xffff, 0xffff, 0xffff, 0xffff };
    for (int missing = 0; missing < 2; missing++) { /* the last block of the burst before; all of it */
        walk_sink k = sink();
        assert(all > 40 && !avatar_stream_init(&s, &k));
        for (size_t i = 0; i < all / 4 * 4; i += 4) {
            uint64_t good[4] = { 0xffff, 0xffff, 0xffff, 0xffff };
            if (i == 20) for (int j = missing ? 0 : 3; j < 4; j++) good[j] = 0;
            for (size_t j = 0; j < 4; j++) data[j] = b[i + j];
            avatar_stream_burst(&s, data, words, good);
            if (i != 20) continue;
            block(none, 16, (uint8_t)(250 + 23), NULL, 0, NULL, 0);
            for (size_t j = 0; j < 4; j++) data[j] = none;
            avatar_stream_burst(&s, data, words, whole);
        }
        avatar_stream_flush(&s);
        assert(s.given_up == (missing ? 4u : 1u) && s.video.units_hurt >= 1);
        /* nothing came out that is not in the stream: each NAL unit is there */
        for (size_t i = 0, next; i < g.len; i = next) {
            for (next = i + 4; next < g.len && memcmp(g.all + next, "\0\0\0\1", 4); next++) {}
            size_t at = 0;
            while (at + next - i <= n && memcmp(v + at, g.all + i, next - i)) at++;
            if (next < g.len) assert(at + next - i <= n && (at + next - i == n || !memcmp(v + at + next - i, "\0\0\0\1", 4)));
        }
        avatar_stream_free(&s);
    }
    /* A transmitter with nothing to say sends empty blocks with numbers of their own: nothing is missing then */
    walk_sink k = sink();
    assert(!avatar_stream_init(&s, &k));
    static uint8_t idle[4][2304];
    for (int i = 0; i < 20; i++) {
        for (int j = 0; j < 4; j++) block(idle[j], 16, (uint8_t)(3 * i + (j < 3 ? j : 2)), NULL, 0, NULL, 0), data[j] = idle[j];
        avatar_stream_burst(&s, data, words, whole);
    }
    assert(!s.given_up && !s.incomplete && s.next == 60);
    avatar_stream_free(&s);
}

/* Numbers begin again after 256 blocks, 0.46 s: after a longer silence they say nothing */
static void test_long_gap(void) {
    static uint8_t v[1 << 20], b[6000][6912];
    static avatar_stream s;
    size_t n = 0;
    for (int k = 0; k < 200; k++) n += picture(v + n, k % 30 == 0, 400, NULL);
    const size_t all = cut(v, n, 16, b, 0);
    assert(all > 400);
    for (size_t gone = 232; gone < 330; gone++) {
        walk_sink k = sink();
        assert(!avatar_stream_init(&s, &k));
        for (size_t i = 0; i < 50; i++) avatar_stream_block(&s, b[i], 16, 0xffff);
        const size_t units = g.units;
        avatar_stream_gap(&s);
        for (size_t i = 50 + gone; i < all; i++) avatar_stream_block(&s, b[i], 16, 0xffff);
        assert(s.repeats == 0 && s.video.units_hurt >= 1);
        /* the slice that was cut must not go on with other bytes */
        assert(g.units > units && !memcmp(g.all, v, g.at[units]));
        for (size_t i = g.at[units], next; i < g.len; i = next) {
            for (next = i + 4; next < g.len && memcmp(g.all + next, "\0\0\0\1", 4); next++) {}
            assert(next - i < 420);
        }
        avatar_stream_free(&s);
    }
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    test_video();
    test_video_loss();
    test_joined();
    test_empty_burst();
    test_long_gap();
    test_osd();
    test_osd_room();
    test_user();
    static uint8_t v[1 << 20];
    size_t n = 0;
    for (int k = 0; k < 60; k++) n += picture(v + n, k % 30 == 0, 100 + rnd() % 900, NULL);
    test_order(v, n);
    for (int a = 1; a < argc; a++) {
        FILE *f = fopen(argv[a], "rb");
        assert(f);
        n = fread(v, 1, sizeof v, f);
        fclose(f);
        printf("%s\n", argv[a]);
        test_order(v, n);
    }
    free(g.all);
    printf("avatar_stream_test: ok\n");
    return 0;
}
