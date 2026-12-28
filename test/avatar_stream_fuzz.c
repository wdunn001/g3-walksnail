/*
 * avatar_stream_fuzz.c: anything at all from the air, into the parsers of avatar_stream.h: the OSD's MSP frames, the HEVC cutter, the user area and the blocks.
 * Built with ASan and UBSan, which stop at the first wrong step. A round's input is made of right pieces, wrong lengths and noise, since noise alone never
 * gets past a checksum. A failing round is found again by its number.
 *
 * avatar_stream_fuzz ROUNDS [FIRST]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_stream.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t g_s;
static uint32_t rnd(uint32_t n) {
    g_s ^= g_s << 13, g_s ^= g_s >> 7, g_s ^= g_s << 17;
    return (uint32_t)(g_s >> 20) % n;
}
static uint8_t odd_byte(void) {
    static const uint8_t k[] = { 0, 0, 0, 1, 1, 3, '$', 'X', 'M', '>', '<', 0xff, 0x5a, 0x0f, 53, 182, 0x80, 0x20, 0x42, 0x0e, 0xfe, 40 << 1, 19 << 1, 1 << 1, 4, 5 };
    return rnd(3) ? k[rnd(sizeof k)] : (uint8_t)rnd(256);
}

static unsigned long g_read; /* the sinks read all they are given */
static void on_unit(void *c, const uint8_t *p, size_t n, int key) { (void)c, (void)key; for (size_t i = 0; i < n; i++) g_read += p[i]; }
static void on_osd(void *c, const walk_osd_screen *s) { (void)c; for (int r = 0; r < WALK_OSD_ROWS; r++) for (int k = 0; k < WALK_OSD_COLS; k++) g_read += s->cell[r][k] + (unsigned)(s->attr[r][k]); }

static uint8_t crc8(const uint8_t *p, size_t n) {
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) for (int k = 7; k >= 0; k--) c = (uint8_t)(c << 1 ^ (((c >> 7) ^ (p[i] >> k & 1)) ? 0xd5 : 0));
    return c;
}

/* An MSP frame: right, or with a length or sum that is not. At most `room` */
static size_t msp(uint8_t *to, size_t room) {
    size_t n = rnd(8) ? rnd(120) : rnd(AVATAR_MSP_MAX + 40);
    if (n + 9 > room) n = room > 9 ? room - 9 : 0;
    if (room < 9) return 0;
    if (rnd(3)) {
        const size_t say = rnd(6) ? n : rnd(65536);
        const uint8_t h[8] = { '$', 'X', '>', 0, 182, 0, (uint8_t)say, (uint8_t)(say >> 8) };
        memcpy(to, h, 8);
        for (size_t i = 0; i < n; i++) to[8 + i] = odd_byte();
        if (n && rnd(2)) to[8] = 53;
        to[8 + n] = (uint8_t)(crc8(to + 3, 5 + n) ^ !rnd(8));
        return 9 + n;
    }
    n %= 256;
    if (n + 6 > room) n = 0;
    const uint8_t h[5] = { '$', 'M', '>', (uint8_t)(rnd(6) ? n : rnd(256)), 182 };
    memcpy(to, h, 5);
    for (size_t i = 0; i < n; i++) to[5 + i] = odd_byte();
    if (n && rnd(2)) to[5] = (uint8_t)rnd(7);
    to[5 + n] = 0;
    for (size_t i = 3; i < 5 + n; i++) to[5 + n] ^= to[i];
    return 6 + n;
}

static void osd_round(avatar_osd *o) {
    static uint8_t raw[AVATAR_MSP_MAX * 3];
    size_t n = 0;
    while (n + 9 < sizeof raw && rnd(6)) {
        n += msp(raw + n, sizeof raw - n);
        for (uint32_t k = rnd(3) ? 0 : rnd(60); k && n < sizeof raw; k--) raw[n++] = odd_byte();
    }
    for (size_t at = 0; at < n;) {
        size_t piece = 1 + rnd(300);
        if (piece > n - at) piece = n - at;
        uint8_t *own = malloc(piece); /* its end is watched */
        assert(own);
        memcpy(own, raw + at, piece);
        (void)avatar_osd_push(o, own, piece);
        free(own);
        assert(o->len < sizeof o->buf);
        at += piece;
    }
}

static void block_round(avatar_stream *s, uint8_t *seq) {
    static uint8_t pay[AVATAR_PAYLOAD_MAX + 5000], data[AVATAR_PARTS_MAX * AVATAR_PART];
    const int parts = 1 << rnd(4) | (rnd(9) ? 0 : 24), use = parts > AVATAR_PARTS_MAX ? AVATAR_PARTS_MAX : parts;
    size_t n = 4;
    memset(pay, 0, sizeof pay);
    while (n < (size_t)use * AVATAR_PART_BYTES && rnd(5)) { /* messages */
        uint8_t *m = pay + n;
        size_t len = 0;
        static const uint8_t k_type[][2] = { { 0x20, 0x42 }, { 0x20, 0x42 }, { 0x20, 0x0e }, { 1, 0 }, { 4, 0 }, { 0, 0 } };
        const uint8_t *t = k_type[rnd(6)];
        m[6] = t[0], m[7] = t[1];
        for (int i = 2; i < 15; i++) m[6 + i] = odd_byte();
        len = 15;
        if (t[1] == 0x42) len += msp(m + 6 + len, 1 + rnd(900));
        else for (uint32_t k = rnd(70); k; k--) m[6 + len++] = odd_byte();
        if (!rnd(6)) len = 1 + rnd((uint32_t)len);
        m[0] = 0xff, m[1] = 0x5a, m[2] = 0x0f, m[3] = (uint8_t)len, m[4] = (uint8_t)(len >> 8);
        m[5] = (uint8_t)(m[0] + m[1] + m[2] + m[3] + m[4] + !rnd(20));
        uint32_t sum = 0;
        for (size_t i = 0; i < len; i++) sum += m[6 + i];
        m[6 + len] = (uint8_t)sum, m[7 + len] = (uint8_t)(sum >> 8);
        n += len + 8;
    }
    size_t all = (size_t)use * AVATAR_PART_BYTES, user = rnd(4) ? (n < all ? n : all) : rnd((uint32_t)all + 1), video = rnd((uint32_t)(all - user) + 1);
    for (size_t i = user; i < user + video;) {
        /* NAL units of the types that matter, short ones too, and bytes that look like the start of one */
        static const uint8_t k_type[] = { 32, 33, 34, 39, 19, 1, 1, 1, 40, 40, 20, 35, 63 };
        const uint8_t head[6] = { 0, 0, 0, 1, (uint8_t)(rnd(9) ? k_type[rnd(sizeof k_type)] * 2u : rnd(256)), 1 };
        for (size_t k = rnd(3) ? 0 : 1; k < 6 && i < user + video; k++) pay[i++] = head[k];
        for (uint32_t k = rnd(9) ? rnd(40) : rnd(2000); k && i < user + video; k--) pay[i++] = rnd(3) ? (uint8_t)rnd(256) : odd_byte();
        if (rnd(3) == 0 && i < user + video) pay[i++] = 0x80;
    }
    if (!rnd(12)) user = rnd(1u << 27), video = rnd(65536); /* it says more than there is */
    *seq = (uint8_t)(*seq + (rnd(6) ? 1 : rnd(4) ? rnd(8) - 3 : rnd(256)));
    for (int k = 0; k < use; k++) {
        uint8_t *p = data + k * AVATAR_PART;
        const uint32_t u = (uint32_t)user * 32u + (rnd(20) ? 0 : rnd(32));
        const uint8_t h[8] = { *seq, (uint8_t)(video >> 8), (uint8_t)video, (uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u, (uint8_t)(rnd(60) ? 0x5a : rnd(256)) };
        memcpy(p, h, 8), memcpy(p + 8, pay + k * AVATAR_PART_BYTES, AVATAR_PART_BYTES);
    }
    const size_t bytes = (size_t)use * AVATAR_PART;
    uint8_t *own = malloc(bytes);
    assert(own);
    memcpy(own, data, bytes);
    uint64_t good = rnd(4) ? ~0ull : (uint64_t)rnd(1u << 24) << 24 | rnd(1u << 24);
    if (use < 32) good &= (1ull << (2 * use)) - 1u;
    avatar_stream_block(s, own, 2 * use, good);
    free(own);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const unsigned long rounds = argc > 1 ? strtoul(argv[1], NULL, 0) : 1000, first = argc > 2 ? strtoul(argv[2], NULL, 0) : 0;
    unsigned long screens = 0, units = 0, messages = 0, bad = 0, resyncs = 0;
    const walk_sink sink = { .access_unit = on_unit, .osd = on_osd };
    for (unsigned long r = first; r < first + rounds; r++) {
        g_s = 0x9e3779b97f4a7c15ull * (r + 1);
        /* each on the heap by itself, so that a step beyond either end is seen */
        avatar_osd *o = malloc(sizeof *o);
        avatar_stream *s = malloc(sizeof *s);
        assert(o && s && !avatar_stream_init(s, &sink));
        avatar_osd_init(o);
        for (int k = 0; k < 6; k++) osd_round(o);
        uint8_t seq = (uint8_t)rnd(256);
        for (int k = 0; k < 60; k++) {
            block_round(s, &seq);
            assert(s->osd.len < sizeof s->osd.buf && s->video.len <= s->video.room);
        }
        if (rnd(2)) avatar_stream_flush(s);
        screens += o->screens + s->osd.screens, units += s->video.units + s->video.units_dropped, messages += s->said.messages, bad += s->said.bad + o->bad, resyncs += s->resyncs;
        avatar_stream_free(s);
        free(s), free(o);
    }
    printf("avatar_stream_fuzz: ok: %lu rounds from %lu: %lu messages, %lu screens, %lu pictures, %lu resyncs, %lu wrong sums\n", rounds, first, messages, screens, units, resyncs, bad);
    /* it must get beyond the sums, or it tests nothing */
    assert(rounds < 100 || (messages > rounds && screens > rounds && units > rounds && bad > rounds && resyncs > 0));
    return 0;
}
