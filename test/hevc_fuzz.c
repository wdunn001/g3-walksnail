/*
 * hevc_fuzz.c — deterministic ASan/UBSan fuzz of HEVC cutting (avatar_stream.c) and walk_pipeline.c picture handling.
 *
 * hevc_fuzz [ROUNDS]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#undef NDEBUG
#include "avatar_stream.h"
#include "hevc_fuzz.h"
#include "walk_pipeline.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ROUNDS_DEFAULT 400u
#define SEEDS          3u

static uint64_t g_s;
static unsigned g_units, g_osd;

static uint32_t rnd(uint32_t n) {
    g_s ^= g_s << 13;
    g_s ^= g_s >> 7;
    g_s ^= g_s << 17;
    return n ? (uint32_t)(g_s >> 20) % n : 0u;
}

static uint64_t all_good(int words) { return words == 64 ? ~0ull : ((1ull << words) - 1ull); }

/* A copy exactly as long as said, so that reading all of it is checked */
static void take_unit(const uint8_t *p, size_t n) {
    assert(n >= 3u);
    uint8_t *own = malloc(n);
    assert(own);
    memcpy(own, p, n);
    assert(!own[0] && !own[1] && (own[2] == 1u || (n > 3u && !own[2] && own[3] == 1u)));
    free(own);
}

/* What the pipeline's receiver was given so far. The receiver changes nothing, so every picture is a piece of it, behind the one before: one that is too long
 * shows here, though the receiver's buffer goes on behind it */
static uint8_t *g_in;
static size_t g_in_n, g_in_at;

static void take_piece(const uint8_t *p, size_t n) {
    take_unit(p, n);
    assert(g_in);
    const uint8_t *at = memmem(g_in + g_in_at, g_in_n - g_in_at, p, n);
    assert(at);
    g_in_at = (size_t)(at - g_in) + n;
}

/* ---- mock video plane (walk_pipeline_test.c) ---- */
static struct {
    int opened, fail_open, fail_next;
    uint8_t *got; /* what was submitted, if somebody wants it */
    size_t got_n, got_room;
    int width, height;
    unsigned submit_ok;
} M;

static unsigned g_open_failed;

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui, int strips) {
    assert(codec == FPVOS_CODEC_HEVC && hide_gui == 1 && strips == 1);
    if (M.fail_open) {
        g_open_failed++;
        return NULL;
    }
    M.opened++;
    M.width = width;
    M.height = height;
    return (fpvos_video_out *)&M;
}
void fpvos_video_close(fpvos_video_out *v) { (void)v; }
void fpvos_video_show_ui(fpvos_video_out *v, int show) { (void)v; (void)show; }
int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us) {
    (void)v;
    (void)pts_us;
    take_piece(au, len);
    if (M.fail_next) {
        M.fail_next--;
        return -1;
    }
    M.submit_ok++;
    if (M.got) {
        assert(M.got_n + len <= M.got_room);
        memcpy(M.got + M.got_n, au, len);
        M.got_n += len;
    }
    return 0;
}
static fpvos_osd_link OSD;
void fpvos_osd_link_screen(fpvos_osd_link *l, const walk_osd_screen *s) { (void)l; (void)s; }

static uint64_t g_now;
static uint64_t now_us(void) { return g_now += 16667; }

/* c: the video that cuts, if it is known. Its buffer is much larger than what is in it */
static void on_au(void *c, const uint8_t *p, size_t n, int k) {
    const avatar_video *v = c;
    (void)k;
    assert(!v || (p == v->buf && n <= v->len));
    take_unit(p, n);
    g_units++;
}
static void on_osd_sink(void *c, const walk_osd_screen *s) {
    (void)c;
    (void)s;
    g_osd++;
}
static void on_telem(void *c, const walk_telemetry *t) { (void)c; (void)t; }

static walk_sink sink_of(avatar_video *v) {
    return (walk_sink){ .ctx = v, .access_unit = on_au, .osd = on_osd_sink, .telemetry = on_telem };
}

/* ---- synthetic HEVC (avatar_stream_test.c) ---- */
static size_t nal(uint8_t *to, int type, int first, int place, size_t n) {
    size_t k = 0;
    to[k++] = 0;
    to[k++] = 0;
    to[k++] = 0;
    to[k++] = 1;
    to[k++] = (uint8_t)(type << 1);
    to[k++] = 1;
    if (type < 32) {
        uint32_t v = first ? 1 : 0;
        int bits = 1;
        if (type >= 16) v <<= 1, bits++;
        v = v << 1 | 1, bits++;
        if (!first) v = v << 8 | (uint32_t)place, bits += 8;
        v = v << (16 - bits) | 1u;
        to[k++] = (uint8_t)(v >> 8);
        to[k++] = (uint8_t)v;
    }
    if (type == 40) {
        const uint8_t sei[] = { 132, 6, 0, 0, 3, 1, 0x80, 9, 8, 0x80 };
        memcpy(to + k, sei, sizeof sei);
        return k + sizeof sei;
    }
    for (size_t i = 0; i < n; i++) to[k++] = (uint8_t)(1 + rnd(255));
    return k;
}

static size_t picture(uint8_t *to, int key, size_t slice) {
    size_t n = 0;
    if (key) {
        n += nal(to + n, 32, 0, 0, 20);
        n += nal(to + n, 33, 0, 0, 40);
        n += nal(to + n, 34, 0, 0, 7);
    }
    n += nal(to + n, 39, 0, 0, 12);
    for (int s = 0; s < 12; s++) n += nal(to + n, key ? 19 : 1, !s, 20 * s, slice);
    return n + nal(to + n, 40, 0, 0, 0);
}

static void block(uint8_t *out, int words, uint8_t seq, const uint8_t *user, size_t un, const uint8_t *vid, size_t vn) {
    uint8_t pay[AVATAR_PAYLOAD_MAX] = { 0 };
    if (un) memcpy(pay, user, un);
    if (vn) memcpy(pay + un, vid, vn < sizeof pay - un ? vn : sizeof pay - un);
    for (int k = 0; k < words / 2; k++) {
        uint8_t *p = out + AVATAR_PART * k;
        const uint32_t u = (uint32_t)un * 32u;
        const uint8_t head[8] = { seq, (uint8_t)(vn >> 8), (uint8_t)vn, (uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u, 0x5a };
        memcpy(p, head, 8);
        memcpy(p + 8, pay + AVATAR_PART_BYTES * k, AVATAR_PART_BYTES);
    }
}

static void flip_bits(uint8_t *p, size_t n, unsigned flips) {
    if (!n) return;
    for (unsigned i = 0; i < flips; i++) {
        const size_t at = (size_t)rnd((uint32_t)n);
        p[at] ^= (uint8_t)(1u << rnd(8));
    }
}

static void mutate_nal_types(uint8_t *p, size_t n, unsigned salt) {
    unsigned changed = 0;
    for (size_t at = 0; at + 5 < n && changed < 3; at++) {
        if (p[at] || p[at + 1] || p[at + 2] || p[at + 3] != 1) continue;
        unsigned type = (salt + 17u * changed) % 63u;
        if (type <= 1u || type == 19u || (type >= 32u && type <= 35u) || type == 39u || type == 40u) type = (type + 23u) % 63u;
        p[at + 4] = (uint8_t)(type << 1);
        changed++;
        at += 4;
    }
}

static void damage_sps(uint8_t *p, size_t n) {
    for (size_t at = 0; at + 12 < n; at++) {
        if (p[at] || p[at + 1] || p[at + 2] || p[at + 3] != 1) continue;
        if (((p[at + 4] >> 1) & 63u) != 33u) continue;
        for (size_t k = 0; k < 12 && at + 6 + k < n; k++) p[at + 6 + k] = (uint8_t)(0xf0u | (k & 15u));
        return;
    }
}

static void scenario_overflow_room(void) {
    avatar_video v;
    walk_sink s = sink_of(&v);
    assert(!avatar_video_init(&v, &s));
    v.open = 1;
    static uint8_t chunk[4096];
    memset(chunk, 0x42, sizeof chunk);
    chunk[0] = 0;
    chunk[1] = 0;
    chunk[2] = 0;
    chunk[3] = 1;
    chunk[4] = (uint8_t)(39 << 1); /* prefix SEI: one NAL, no picture boundary */
    chunk[5] = 1;
    for (unsigned i = 0; i < 600u; i++) avatar_video_push(&v, chunk, sizeof chunk);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void scenario_sei_partial(void) {
    avatar_video v;
    walk_sink s = sink_of(&v);
    assert(!avatar_video_init(&v, &s));
    v.open = 1;
    static uint8_t buf[1 << 16];
    size_t n = picture(buf, 1, 80);
    avatar_video_push(&v, buf, n - 3); /* cut before terminating 0x80 */
    avatar_video_push(&v, buf + n - 3, 3);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void scenario_direct_video(void) {
    static uint8_t raw[1 << 18];
    size_t n = 0;
    for (int k = 0; k < 6; k++) n += picture(raw + n, k % 3 == 0, 120 + rnd(200));
    avatar_video v;
    walk_sink s = sink_of(&v);
    assert(!avatar_video_init(&v, &s));
    for (size_t at = 0; at < n;) {
        const size_t piece = 1u + rnd(500);
        const size_t m = n - at < piece ? n - at : piece;
        avatar_video_push(&v, raw + at, m);
        at += m;
    }
    avatar_video_lost(&v);
    avatar_video_push(&v, raw + n / 2, n - n / 2);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static uint8_t crc8(const uint8_t *p, size_t len) {
    uint8_t c = 0;
    for (size_t i = 0; i < len; i++) for (int k = 7; k >= 0; k--) c = (uint8_t)(c << 1 ^ (((c >> 7) ^ (p[i] >> k & 1)) ? 0xd5 : 0));
    return c;
}

static void scenario_osd(void) {
    avatar_osd o;
    avatar_osd_init(&o);
    uint8_t frame[200];
    const uint8_t dp[] = { 3, 0, 0, 0, 'A' };
    size_t n = 0;
    const uint8_t h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)sizeof dp, 0 };
    memcpy(frame, h, 8);
    memcpy(frame + 8, dp, sizeof dp);
    frame[8 + sizeof dp] = crc8(frame + 3, 5 + sizeof dp);
    n = 9 + sizeof dp;
    const uint8_t show[] = { 4 };
    const uint8_t h2[8] = { '$', 'X', '>', 0, 182, 0, 1, 0 };
    memcpy(frame + n, h2, 8);
    memcpy(frame + n + 8, show, 1);
    frame[n + 9] = crc8(frame + n + 3, 6);
    n += 10;
    static uint8_t whole[80];
    const uint8_t body[] = { 53, 0, 0, 7, 2, 3, 0, 'X', 0 };
    const uint8_t h3[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)sizeof body, 0 };
    memcpy(whole, h3, 8);
    memcpy(whole + 8, body, sizeof body);
    whole[8 + sizeof body] = crc8(whole + 3, 5 + sizeof body);
    avatar_osd_push(&o, frame, n);
    avatar_osd_push(&o, whole, 9 + sizeof body);
    uint8_t bad[12] = { '$', 'X', '>', 0, 182, 0, 2, 0, 0, 0, 0, 0xff };
    avatar_osd_push(&o, bad, sizeof bad);
    /* Longest holding pattern (avatar_stream_test.c test_osd_room): never reaches sizeof o.buf. */
    avatar_osd o2;
    avatar_osd_init(&o2);
    static uint8_t maxdp[AVATAR_MSP_MAX + 9];
    const uint8_t v2h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)AVATAR_MSP_MAX, (uint8_t)(AVATAR_MSP_MAX >> 8) };
    memcpy(maxdp, v2h, sizeof v2h);
    memset(maxdp + 8, 0, AVATAR_MSP_MAX);
    maxdp[8 + AVATAR_MSP_MAX] = crc8(maxdp + 3, 5 + AVATAR_MSP_MAX);
    for (size_t k = 0; k < sizeof maxdp; k++) avatar_osd_push(&o2, maxdp + k, 1); /* completes max-size DisplayPort payload */
}

static size_t say(uint8_t *to, const uint8_t *p, size_t n) {
    uint8_t h[6] = { 0xff, 0x5a, 0x0f, (uint8_t)n, (uint8_t)(n >> 8), 0 };
    uint32_t sum = 0;
    for (int i = 0; i < 5; i++) h[5] = (uint8_t)(h[5] + h[i]);
    for (size_t i = 0; i < n; i++) sum += p[i];
    memcpy(to, h, 6);
    memcpy(to + 6, p, n);
    to[6 + n] = (uint8_t)sum;
    to[7 + n] = (uint8_t)(sum >> 8);
    return n + 8;
}

static void scenario_stream(void) {
    static uint8_t vid[1 << 16], blk[AVATAR_PARTS_MAX * AVATAR_PART];
    const size_t vn = picture(vid, 1, 150);
    avatar_stream st;
    walk_sink sink = sink_of(&st.video);
    assert(!avatar_stream_init(&st, &sink));
    block(blk, 16, 1, NULL, 0, vid, vn);
    const uint64_t all16 = all_good(16);
    avatar_stream_block(&st, blk, 16, all16);
    /* late repeat of an earlier sequence number */
    avatar_stream_block(&st, blk, 16, all16);
    uint8_t m[15 + 32];
    memset(m, 0, 15);
    m[0] = 0x20;
    m[1] = 0x42;
    const uint8_t osd_dp[] = { 4 };
    const uint8_t msp_h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)sizeof osd_dp, 0 };
    memcpy(m + 15, msp_h, 8);
    memcpy(m + 23, osd_dp, sizeof osd_dp);
    m[15 + 8 + sizeof osd_dp] = crc8(m + 18, 5 + sizeof osd_dp);
    const size_t mlen = 15 + 9 + sizeof osd_dp;
    uint8_t pay[256];
    uint8_t fmt[25];
    memset(fmt, 0, sizeof fmt);
    fmt[0] = 4;
    size_t pn = say(pay, fmt, sizeof fmt);
    pn += say(pay + pn, m, mlen);
    block(blk, 16, 2, pay, pn, NULL, 0);
    avatar_stream_block(&st, blk, 16, all16);
    block(blk, 16, 3, NULL, 0, vid, vn / 3);
    avatar_stream_block(&st, blk, 16, all16 & ~3ull); /* missing one 280-byte payload part (first video bytes) */
    uint8_t bad_user[16] = { 0, 0, 0, 0, 0xff, 0x5a, 0x0f, 4, 0, 6, 1, 2, 3, 4, 0xff, 0xff };
    block(blk, 16, 5, bad_user, sizeof bad_user, NULL, 0);
    avatar_stream_block(&st, blk, 16, all16);
    /* three blocks far ahead of next while it is still small (later wait-loop seq 4..n resets strange) */
    block(blk, 16, 220, NULL, 0, vid, 64);
    avatar_stream_block(&st, blk, 16, all16);
    avatar_stream_block(&st, blk, 16, all16);
    avatar_stream_block(&st, blk, 16, all16);
    for (int k = 4; k <= AVATAR_WAIT + 6; k++) {
        block(blk, 16, (uint8_t)k, NULL, 0, vid, vn / 4);
        avatar_stream_block(&st, blk, 16, 0);
    }
    uint8_t junk[AVATAR_PART];
    memset(junk, 0xff, sizeof junk);
    junk[7] = 0x5a;
    avatar_stream_block(&st, junk, 4, 3u);
    block(blk, 16, (uint8_t)250, NULL, 0, vid, vn / 2);
    for (int k = 0; k < 3; k++) avatar_stream_block(&st, blk, 16, all16);
    block(blk, 16, (uint8_t)251, NULL, 0, vid, vn / 2);
    avatar_stream_block(&st, blk, 16, all16);
    avatar_stream_flush(&st);
    avatar_stream_free(&st);
}

static void feed_hevc(walk_pipeline *p, const uint8_t *data, size_t len, size_t piece, size_t drop_at, size_t drop_len) {
    const walk_sink sink = walk_pipeline_sink(p);
    const walk_receiver_ops *ops = walk_receiver_file();
    void *rx = ops->open(&sink);
    g_in = malloc(len);
    g_in_n = g_in_at = 0;
    assert(rx && g_in);
    for (size_t at = 0; at < len;) {
        if (drop_len && at >= drop_at && at < drop_at + drop_len) {
            at = drop_at + drop_len;
            continue;
        }
        size_t span = len - at;
        if (drop_len && at < drop_at && at + span > drop_at) span = drop_at - at;
        const size_t m = span < piece ? span : piece;
        const walk_dsp_result r = { .type = WALK_DSP_HEVC_BYTES, .data = data + at, .len = m };
        memcpy(g_in + g_in_n, data + at, m);
        g_in_n += m;
        assert(ops->push_dsp(rx, &r) == 0);
        at += m;
    }
    ops->flush(rx);
    ops->close(rx);
    free(g_in);
    g_in = NULL;
}

static void load_file(const char *path, uint8_t **out, size_t *n) {
    FILE *f = fopen(path, "rb");
    assert(f && fseek(f, 0, SEEK_END) == 0);
    const long sz = ftell(f);
    rewind(f);
    assert(sz > 0);
    *n = (size_t)sz;
    *out = malloc(*n);
    assert(*out && fread(*out, 1, *n, f) == *n);
    fclose(f);
}

static void scenario_pipeline_files(void) {
    uint8_t *p720 = NULL, *p1080 = NULL;
    size_t n720 = 0, n1080 = 0;
    load_file("test/data/testsrc-720p.h265", &p720, &n720);
    load_file("test/data/testsrc-1080p.h265", &p1080, &n1080);
    memset(&M, 0, sizeof M);
    walk_pipeline pipe;
    walk_pipeline_init(&pipe, &OSD, 0, now_us);
    M.got = malloc(n720);
    M.got_room = n720;
    assert(M.got);
    feed_hevc(&pipe, p720, n720, 17, 0, 0);
    assert(M.got_n == n720 && !memcmp(M.got, p720, n720)); /* cut into pictures, and nothing lost or added */
    free(M.got);
    M.got = NULL;
    /* size change on a later keyframe */
    feed_hevc(&pipe, p1080, n1080, 4096, 0, 0);
    walk_pipeline_close(&pipe);
    free(p720);
    free(p1080);
}

static void scenario_pipeline_submit_fail(void) {
    uint8_t *p = NULL;
    size_t n = 0;
    load_file("test/data/testsrc-720p.h265", &p, &n);
    memset(&M, 0, sizeof M);
    M.fail_next = 2;
    walk_pipeline pipe;
    walk_pipeline_init(&pipe, &OSD, 1, now_us); /* pace_sleep */
    feed_hevc(&pipe, p, n, 1, 0, 0);
    walk_pipeline_close(&pipe);
    free(p);
}

static size_t user_payload(uint8_t *to, size_t room, unsigned r) {
    size_t n = 4;
    memset(to, 0, room);
    if (room < 32) return room;
    if (r % 2 == 0) {
        uint8_t m[15 + 32];
        memset(m, 0, sizeof m);
        m[0] = 0x20;
        m[1] = 0x42;
        const uint8_t osd_dp[] = { 4 };
        const uint8_t msp_h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)sizeof osd_dp, 0 };
        memcpy(m + 15, msp_h, 8);
        memcpy(m + 23, osd_dp, sizeof osd_dp);
        m[15 + 8 + sizeof osd_dp] = crc8(m + 18, 5 + sizeof osd_dp);
        const size_t mlen = 15 + 9 + sizeof osd_dp;
        if (n + mlen + 8 <= room) n += say(to + n, m, mlen);
    }
    if (r % 3 == 0 && n + 24 <= room) {
        static const uint8_t bad[] = { 1, 5, 3, 0x19, 1, 2, 3, 0x1d, 4, 5, 6 };
        const size_t at = n;
        n += say(to + n, bad, sizeof bad);
        to[at + 5] ^= 0x40; /* corrupt message header checksum */
    }
    return n;
}

static void scenario_pipeline_drop_early(void) {
    static uint8_t nonkey[32] = { 0, 0, 0, 1, 2, 1, 0, 0 };
    walk_pipeline pipe;
    walk_pipeline_init(&pipe, &OSD, 0, now_us);
    walk_sink s = walk_pipeline_sink(&pipe);
    s.access_unit(s.ctx, nonkey, sizeof nonkey, 0);
    walk_telemetry t = { 0 };
    s.telemetry(s.ctx, &t);
    walk_osd_screen scr;
    memset(&scr, 0, sizeof scr);
    s.osd(s.ctx, &scr);
    walk_pipeline_close(&pipe);
}

static void scenario_param_splits(void) {
    static uint8_t buf[4096];
    size_t n = 0;
    n += nal(buf + n, 32, 0, 0, 12);
    n += nal(buf + n, 33, 0, 0, 20);
    n += nal(buf + n, 34, 0, 0, 6);
    n += nal(buf + n, 19, 1, 0, 80);
    n += nal(buf + n, 32, 0, 0, 8);
    avatar_video v;
    walk_sink s = sink_of(&v);
    assert(!avatar_video_init(&v, &s));
    v.open = 1;
    avatar_video_push(&v, buf, n);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void scenario_unit_drop(void) {
    static uint8_t raw[4096];
    const size_t n = picture(raw, 0, 200); /* P picture */
    avatar_video v;
    walk_sink s = sink_of(&v);
    assert(!avatar_video_init(&v, &s));
    avatar_video_push(&v, raw, n);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void scenario_pre_start_bytes(void) {
    avatar_video v;
    walk_sink s = sink_of(&v);
    assert(!avatar_video_init(&v, &s));
    static const uint8_t junk[] = { 'g', 0, 0, 0, 1, 19, 1, 0, 0 };
    avatar_video_push(&v, junk, sizeof junk);
    static const uint8_t sc[] = { 0, 0, 0, 1, (uint8_t)(38 << 1) };
    avatar_video_push(&v, sc, 5);
    avatar_video_push(&v, sc, sizeof sc);
    avatar_video_free(&v);
}

static void fuzz_round_stream(avatar_stream *st, uint8_t *seq, unsigned r) {
    static uint8_t user[AVATAR_PAYLOAD_MAX];
    static uint8_t vid[1 << 15];
    static uint8_t blk[AVATAR_PARTS_MAX * AVATAR_PART];
    const int parts = 10 + (int)rnd(AVATAR_PARTS_MAX - 9);
    const int words = 2 * parts;
    const size_t room = (size_t)parts * AVATAR_PART_BYTES;
    const int key = rnd(3u) == 0u;
    size_t vn = picture(vid, key, 80 + rnd(220));
    const unsigned mode = r % 5u;
    if (mode == 0 && vn > 24) vn -= 1u + rnd((uint32_t)(vn / 3u));
    if (mode == 1) flip_bits(vid, vn, 3 + rnd(8));
    if (mode == 2) mutate_nal_types(vid, vn, r + 7u);
    if (mode == 3) damage_sps(vid, vn);
    size_t un = user_payload(user, room, r);
    if (un > room) un = room;
    if (vn > room - un) vn = room - un;
    if (r % 13u == 0u) *seq = (uint8_t)(*seq + AVATAR_WAIT + 20u);
    block(blk, words, *seq, user, un, vid, vn);
    uint64_t good = all_good(words);
    if (mode == 4 || r % 11u == 0u) {
        size_t first_video_part = un / AVATAR_PART_BYTES;
        if (first_video_part >= (size_t)parts) first_video_part = 0;
        const size_t avail = (size_t)parts - first_video_part;
        const size_t miss = first_video_part + (avail ? (size_t)rnd((uint32_t)avail) : 0u);
        good &= ~(3ull << (2u * miss));
    }
    if (r % 9u == 0u) good &= ~(1ull << rnd((uint32_t)words));
    avatar_stream_block(st, blk, words, good);
    if (r % 7u == 0u) avatar_stream_block(st, blk, words, good);
    if (r % 17u == 0u) avatar_stream_flush(st);
    (*seq)++;
}

static uint8_t *g_real[2]; /* test/data: 720p, 1080p */
static size_t g_real_n[2];
enum { TAKEN = 1 << 16 }; /* of a real stream: its parameter sets and the first pictures */

static void fuzz_round_pipeline(unsigned r) {
    static uint8_t mut[TAKEN];
    const unsigned which = rnd(2u);
    size_t n = g_real_n[which] < TAKEN ? g_real_n[which] : TAKEN;
    memcpy(mut, g_real[which], n);
    size_t drop_at = 0, drop_len = 0;
    switch (r % 5u) {
    case 0:
        break;
    case 1:
        n -= 1u + rnd((uint32_t)(n / 4u));
        break;
    case 2:
        flip_bits(mut, n, 4 + rnd(9));
        break;
    case 3:
        mutate_nal_types(mut, n, 0x31u + r);
        break;
    default:
        if (rnd(2u)) damage_sps(mut, n);
        drop_at = n / 3u;
        drop_len = 4u + rnd(24);
        break;
    }
    walk_pipeline pipe;
    memset(&M, 0, sizeof M);
    M.fail_open = r % 11u == 7u;
    M.fail_next = r % 7u == 3u ? 2 : 0;
    walk_pipeline_init(&pipe, &OSD, 0, now_us);
    feed_hevc(&pipe, mut, n, 1u + rnd(320), drop_at, drop_len);
    if (r % 4u == 0u) { /* the other size after it */
        const size_t m = g_real_n[!which] < TAKEN ? g_real_n[!which] : TAKEN;
        feed_hevc(&pipe, g_real[!which], m, 3u + rnd(640), 0, 0);
    }
    walk_pipeline_close(&pipe);
}

static void run_seed(uint64_t seed, unsigned rounds) {
    g_s = seed;
    g_units = g_osd = g_open_failed = 0;
    scenario_overflow_room();
    scenario_sei_partial();
    scenario_pre_start_bytes();
    scenario_unit_drop();
    scenario_param_splits();
    scenario_direct_video();
    scenario_osd();
    scenario_stream();
    scenario_pipeline_drop_early();
    scenario_pipeline_files();
    scenario_pipeline_submit_fail();
    avatar_stream_fuzz_hit a0 = *avatar_stream_fuzz_hits();
    walk_pipeline_fuzz_hit w0 = *walk_pipeline_fuzz_hits();
    avatar_stream st;
    walk_sink s = sink_of(&st.video);
    assert(!avatar_stream_init(&st, &s));
    uint8_t seq = 42;
    for (unsigned r = 0; r < rounds; r++) fuzz_round_stream(&st, &seq, r);
    avatar_stream_flush(&st);
    avatar_stream_free(&st);
    for (unsigned r = 0; r < rounds / 4u + 8u; r++) fuzz_round_pipeline(r);
    const avatar_stream_fuzz_hit *a1 = avatar_stream_fuzz_hits();
    const walk_pipeline_fuzz_hit *w1 = walk_pipeline_fuzz_hits();
    assert(a1->msg_bad > a0.msg_bad);
    assert(a1->msg_osd_embed > a0.msg_osd_embed);
    assert(a1->incomplete > a0.incomplete);
    assert(a1->part_lost > a0.part_lost);
    assert(w1->drop_idle > w0.drop_idle);
    /* the deep paths, by the random rounds alone: what the scenarios above did is not counted */
    assert(a1->unit_open > a0.unit_open);
    assert(a1->unit_hurt > a0.unit_hurt);
    assert(a1->msg_ok > a0.msg_ok);
    assert(w1->video_open > w0.video_open);
    assert(w1->submit_ok > w0.submit_ok);
    assert(w1->drop_submit_fail > w0.drop_submit_fail);
    assert(w1->size_change_fail > w0.size_change_fail);
    assert(g_open_failed > 0u); /* only the random rounds have that */
}

#define NEED(F) assert((F) > 0u && "never reached " #F)

static void assert_hits(void) {
    const avatar_stream_fuzz_hit *a = avatar_stream_fuzz_hits();
    const walk_pipeline_fuzz_hit *w = walk_pipeline_fuzz_hits();
    assert(a && w);
    NEED(a->room_overflow);
    NEED(a->skip_sync);
    NEED(a->push_short_nal);
    NEED(a->pre_start);
    NEED(a->sei_picture_end);
    NEED(a->sei_complete);
    NEED(a->sei_need_more);
    NEED(a->slice_boundary);
    NEED(a->slice_irap);
    NEED(a->param_boundary);
    NEED(a->param_set);
    NEED(a->unit_open);
    NEED(a->unit_drop);
    NEED(a->unit_hurt);
    NEED(a->video_lost);
    NEED(a->video_flush);
    NEED(a->osd_bad);
    NEED(a->osd_whole);
    NEED(a->osd_dp_show);
    NEED(a->msg_bad);
    NEED(a->msg_ok);
    NEED(a->msg_osd_embed);
    NEED(a->given_up);
    NEED(a->incomplete);
    NEED(a->part_lost);
    NEED(a->block_unread);
    NEED(a->resync);
    NEED(a->repeat);
    NEED(w->video_open);
    NEED(w->size_change_fail);
    NEED(w->drop_idle);
    NEED(w->drop_submit_fail);
    NEED(w->submit_ok);
    NEED(w->pace_sleep);
    NEED(w->osd_hook);
    NEED(w->telem_hook);
    assert(g_units > 0u);
    assert(g_osd > 0u);
    printf("hevc_fuzz: stream room %u sei %u/%u slice %u units %u/%u osd %u block %u resync %u | pipe open %u resize %u drop %u/%u ok %u\n",
           a->room_overflow, a->sei_complete, a->sei_picture_end, a->slice_boundary, a->unit_open, a->unit_drop, a->osd_whole, a->block_unread, a->resync,
           w->video_open, w->size_change_fail, w->drop_idle, w->drop_submit_fail, w->submit_ok);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const unsigned rounds = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 0) : ROUNDS_DEFAULT;
    avatar_stream_fuzz_hit_reset();
    walk_pipeline_fuzz_hit_reset();
    static const uint64_t seeds[SEEDS] = { 0x9e3779b97f4a7c15ull, 0xc0ffee00deadbeefull, 0x243f6a8885a308d3ull };
    load_file("test/data/testsrc-720p.h265", &g_real[0], &g_real_n[0]);
    load_file("test/data/testsrc-1080p.h265", &g_real[1], &g_real_n[1]);
    for (unsigned s = 0; s < SEEDS; s++) run_seed(seeds[s], rounds);
    assert_hits();
    free(g_real[0]);
    free(g_real[1]);
    printf("hevc_fuzz: ok (%u rounds x %u seeds)\n", rounds, SEEDS);
    return 0;
}