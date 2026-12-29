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

static uint8_t rnd8(void) { return (uint8_t)rnd(256); }

/* ---- mock video plane (walk_pipeline_test.c) ---- */
static struct {
    int opened, fail_open, fail_next;
    int width, height;
    unsigned submit_ok;
} M;

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui, int strips) {
    assert(codec == FPVOS_CODEC_HEVC && hide_gui == 1 && strips == 1);
    if (M.fail_open) return NULL;
    M.opened++;
    M.width = width;
    M.height = height;
    return (fpvos_video_out *)&M;
}
void fpvos_video_close(fpvos_video_out *v) { (void)v; }
void fpvos_video_show_ui(fpvos_video_out *v, int show) { (void)v; (void)show; }
int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us) {
    (void)v;
    (void)au;
    (void)len;
    (void)pts_us;
    if (M.fail_next) {
        M.fail_next--;
        return -1;
    }
    M.submit_ok++;
    return 0;
}
static fpvos_osd_link OSD;
void fpvos_osd_link_screen(fpvos_osd_link *l, const walk_osd_screen *s) { (void)l; (void)s; }

static uint64_t g_now;
static uint64_t now_us(void) { return g_now += 16667; }

static void on_au(void *c, const uint8_t *p, size_t n, int k) {
    (void)c;
    (void)p;
    (void)n;
    (void)k;
    g_units++;
}
static void on_osd_sink(void *c, const walk_osd_screen *s) {
    (void)c;
    (void)s;
    g_osd++;
}
static void on_telem(void *c, const walk_telemetry *t) { (void)c; (void)t; }

static walk_sink null_sink(void) {
    return (walk_sink){ .access_unit = on_au, .osd = on_osd_sink, .telemetry = on_telem };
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

static void regression_overflow_room(void) {
    walk_sink s = null_sink();
    avatar_video v;
    assert(!avatar_video_init(&v, &s));
    v.open = 1;
    static uint8_t chunk[4096];
    memset(chunk, 0x42, sizeof chunk);
    chunk[0] = 0;
    chunk[1] = 0;
    chunk[2] = 0;
    chunk[3] = 1;
    chunk[4] = (uint8_t)(38 << 1); /* prefix SEI: one NAL, no picture boundary */
    chunk[5] = 1;
    for (unsigned i = 0; i < 600u; i++) avatar_video_push(&v, chunk, sizeof chunk);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void regression_sei_partial(void) {
    walk_sink s = null_sink();
    avatar_video v;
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
    walk_sink s = null_sink();
    avatar_video v;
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
    const uint8_t v2h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)AVATAR_MSP_MAX, (uint8_t)(AVATAR_MSP_MAX >> 8) };
    for (size_t k = 0; k < sizeof v2h; k++) avatar_osd_push(&o2, v2h + k, 1);
    static const uint8_t zero = 0;
    for (size_t k = 0; k < (size_t)AVATAR_MSP_MAX - 1u; k++) avatar_osd_push(&o2, &zero, 1);
    avatar_osd_push(&o2, &zero, 1); /* completes max-size DisplayPort payload */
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
    walk_sink sink = null_sink();
    assert(!avatar_stream_init(&st, &sink));
    block(blk, 16, 1, NULL, 0, vid, vn);
    const uint64_t all16 = (1ull << 16) - 1ull;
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
    avatar_stream_block(&st, blk, 16, all16 & ~(0xfull << 8)); /* missing one 288-byte part */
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

static void feed_hevc(walk_pipeline *p, const uint8_t *data, size_t len, size_t piece) {
    const walk_sink sink = walk_pipeline_sink(p);
    const walk_receiver_ops *ops = walk_receiver_file();
    void *rx = ops->open(&sink);
    assert(rx);
    for (size_t at = 0; at < len; at += piece) {
        const walk_dsp_result r = { .type = WALK_DSP_HEVC_BYTES, .data = data + at, .len = len - at < piece ? len - at : piece };
        assert(ops->push_dsp(rx, &r) == 0);
    }
    ops->flush(rx);
    ops->close(rx);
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
    feed_hevc(&pipe, p720, n720, 17);
    /* size change on a later keyframe */
    feed_hevc(&pipe, p1080, n1080, 4096);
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
    feed_hevc(&pipe, p, n, 1);
    walk_pipeline_close(&pipe);
    free(p);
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
    walk_sink s = null_sink();
    avatar_video v;
    assert(!avatar_video_init(&v, &s));
    v.open = 1;
    avatar_video_push(&v, buf, n);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void scenario_unit_drop(void) {
    static uint8_t raw[4096];
    const size_t n = picture(raw, 0, 200); /* P picture */
    walk_sink s = null_sink();
    avatar_video v;
    assert(!avatar_video_init(&v, &s));
    avatar_video_push(&v, raw, n);
    avatar_video_flush(&v);
    avatar_video_free(&v);
}

static void scenario_pre_start_bytes(void) {
    walk_sink s = null_sink();
    avatar_video v;
    assert(!avatar_video_init(&v, &s));
    static const uint8_t junk[] = { 'g', 0, 0, 0, 1, 19, 1, 0, 0 };
    avatar_video_push(&v, junk, sizeof junk);
    static const uint8_t sc[] = { 0, 0, 0, 1, (uint8_t)(38 << 1) };
    avatar_video_push(&v, sc, 5);
    avatar_video_push(&v, sc, sizeof sc);
    avatar_video_free(&v);
}

static void fuzz_round_stream(unsigned r) {
    static uint8_t pay[AVATAR_PAYLOAD_MAX + 2000], data[AVATAR_PARTS_MAX * AVATAR_PART];
    const int parts = 8 + (int)rnd(16);
    size_t n = 4;
    memset(pay, 0, sizeof pay);
    while (n < (size_t)parts * AVATAR_PART_BYTES && rnd(5)) {
        static const uint8_t head[6] = { 0, 0, 0, 1, 38, 1 };
        for (size_t i = 0; i < 6 && n < (size_t)parts * AVATAR_PART_BYTES; i++) pay[n++] = head[i];
        for (unsigned k = 0; k < rnd(400) && n < (size_t)parts * AVATAR_PART_BYTES; k++) pay[n++] = rnd8();
    }
    const size_t all = (size_t)parts * AVATAR_PART_BYTES;
    const size_t video = rnd((uint32_t)all + 1);
    const uint8_t seq = (uint8_t)(r & 255);
    for (int k = 0; k < parts; k++) {
        uint8_t *p = data + k * AVATAR_PART;
        const uint8_t h[8] = { seq, (uint8_t)(video >> 8), (uint8_t)video, 0, 0, 0, 0, 0x5a };
        memcpy(p, h, 8);
        memcpy(p + 8, pay + k * AVATAR_PART_BYTES, AVATAR_PART_BYTES);
    }
    avatar_stream st;
    walk_sink s = null_sink();
    assert(!avatar_stream_init(&st, &s));
    uint64_t good = rnd(4) ? ~0ull : (uint64_t)rnd(1u << 20);
    avatar_stream_block(&st, data, 2 * parts, good);
    if (rnd(3) == 0) avatar_stream_flush(&st);
    avatar_stream_free(&st);
}

static void run_seed(uint64_t seed, unsigned rounds) {
    g_s = seed;
    g_units = g_osd = 0;
    regression_overflow_room();
    regression_sei_partial();
    scenario_pre_start_bytes();
    scenario_unit_drop();
    scenario_param_splits();
    scenario_direct_video();
    scenario_osd();
    scenario_stream();
    scenario_pipeline_drop_early();
    scenario_pipeline_files();
    scenario_pipeline_submit_fail();
    avatar_stream st;
    walk_sink s = null_sink();
    assert(!avatar_stream_init(&st, &s));
    for (unsigned r = 0; r < rounds; r++) fuzz_round_stream(r);
    avatar_stream_flush(&st);
    avatar_stream_free(&st);
}

#define NEED(F) assert((F) > 0u && "fuzz never reached " #F)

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
    for (unsigned s = 0; s < SEEDS; s++) run_seed(seeds[s], rounds);
    assert_hits();
    printf("hevc_fuzz: ok (%u rounds x %u seeds)\n", rounds, SEEDS);
    return 0;
}