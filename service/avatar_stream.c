/*
 * avatar_stream.c: see avatar_stream.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_stream.h"

#include <stdlib.h>
#include <string.h>

#include "fpvos_sps.h"
#include "hevc_fuzz.h"

#ifdef HEVC_FUZZ_COUNTERS
static avatar_stream_fuzz_hit g_as_fuzz;

void avatar_stream_fuzz_hit_reset(void) { memset(&g_as_fuzz, 0, sizeof g_as_fuzz); }
const avatar_stream_fuzz_hit *avatar_stream_fuzz_hits(void) { return &g_as_fuzz; }
#define AS_HIT(F) (g_as_fuzz.F++)
#else
#define AS_HIT(F) ((void)0)
#endif

/* ---- the HEVC stream ---- */

#define UNIT_MAX (2u << 20)
enum { IRAP_FIRST = 16, IRAP_LAST = 23, VPS = 32, SPS = 33, PPS = 34, AUD = 35, SEI_BEFORE = 39, SEI_AFTER = 40 };

int avatar_video_init(avatar_video *v, const walk_sink *sink) {
    memset(v, 0, sizeof *v);
    v->sink = *sink;
    v->room = UNIT_MAX;
    v->buf = malloc(v->room);
    v->last = -1;
    return v->buf ? 0 : -1;
}

void avatar_video_free(avatar_video *v) {
    free(v->buf);
    v->buf = NULL;
}

/* The first n bytes are an access unit: out with them. n = 0: a loss cut all there was of the picture, and `hurt` stays for the next one */
static void unit_out(avatar_video *v, size_t n) {
    if (v->picture && n) {
        if (v->key && !v->hurt && (v->open || v->sets == 7)) v->open = 1;
        if (v->open) {
            v->units++;
            v->units_hurt += (uint32_t)v->hurt;
            AS_HIT(unit_open);
            if (v->hurt) AS_HIT(unit_hurt);
            if (v->sink.access_unit) v->sink.access_unit(v->sink.ctx, v->buf, n, v->key && !v->hurt);
        } else {
            AS_HIT(unit_drop);
            v->units_dropped++;
        }
        v->sets = 0;
        v->hurt = 0;
    }
    memmove(v->buf, v->buf + n, v->len - n);
    v->len -= n;
    v->nal -= v->nal >= n ? n : v->nal;
    v->picture = v->key = 0;
    v->last = -1;
}

/* A suffix SEI message ends its picture, and it says itself how long it is: no need to wait for the next picture to know that this one is complete.
 * p: behind the start code. Its length if all of it is there, else 0. */
static size_t sei_length(const uint8_t *p, size_t n) {
    size_t at = 2;
    unsigned zeros = 0;
    long left = 0;      /* of the payload */
    int field = 0;      /* 0: type, 1: size, 2: payload */
    long size = 0;
    for (; at < n; at++) {
        const uint8_t b = p[at];
        if (zeros >= 2 && b == 3) { zeros = 0; continue; }
        zeros = b ? 0 : zeros + 1;
        if (field == 0) {
            if (b == 0x80 && size == -1) {
                AS_HIT(sei_complete);
                return at + 1;
            }
            if (b != 0xff) field = 1, size = 0;
        } else if (field == 1) {
            size += b;
            if (b != 0xff) left = size, field = left ? 2 : 0, size = left ? 0 : -1;
        } else if (!--left) field = 0, size = -1;
    }
    AS_HIT(sei_need_more);
    return 0;
}

/* The NAL unit at v->nal has enough of itself to be told: does it begin another picture? */
static void look(avatar_video *v) {
    const uint8_t *p = v->buf + v->nal + v->head;
    const size_t n = v->len - v->nal - (size_t)v->head;
    if (n < 2) {
        AS_HIT(push_short_nal);
        return;
    }
    const int type = p[0] >> 1 & 63, slice = type < 32;
    int place = 0;
    if (slice) {
        if (n < 8) return; /* no slice is shorter */
        fpvos_bits b = { p + 2, n - 2, 0 };
        const int first = (int)fpvos_bits_get(&b, 1);
        if (type >= IRAP_FIRST && type <= IRAP_LAST) (void)fpvos_bits_get(&b, 1);
        (void)fpvos_bits_ue(&b); /* its picture parameter set */
        place = first ? 0 : (int)fpvos_bits_get(&b, 8);
        if (v->picture && (first || place <= v->last)) {
            AS_HIT(slice_boundary);
            unit_out(v, v->nal);
        }
        v->last = place;
        v->picture = 1;
        if (type >= IRAP_FIRST && type <= 21) AS_HIT(slice_irap);
        v->key |= type >= IRAP_FIRST && type <= 21;
    } else {
        const int before = (type >= VPS && type <= AUD) || type == SEI_BEFORE || (type >= 41 && type <= 44) || (type >= 48 && type <= 55);
        if (v->picture && before) {
            AS_HIT(param_boundary);
            unit_out(v, v->nal);
        }
        if (type == VPS && !v->picture && v->hurt) {
            /* What is missing was before this key picture, and what is left of that is of no use */
            memmove(v->buf, v->buf + v->nal, v->len - v->nal);
            v->len -= v->nal, v->nal = 0;
            v->hurt = v->sets = 0;
            p = v->buf + v->head;
        }
        if (type >= VPS && type <= PPS) {
            AS_HIT(param_set);
            v->sets |= 1 << (type - VPS);
        }
    }
    v->known = 1 + type;
}

void avatar_video_push(avatar_video *v, const uint8_t *p, size_t n) {
    for (size_t k = 0; k < n; k++) {
        const uint8_t b = p[k];
        if (v->len == v->room) { /* no picture is so long */
            AS_HIT(room_overflow);
            v->len = v->nal = 0;
            v->head = v->known = v->picture = v->key = 0;
            v->last = -1;
            v->hurt = v->skip = 1;
        }
        if (b == 1 && v->zeros >= 2) {
            /* a start code, with the zero ahead of it if there is one */
            const unsigned z = v->zeros > 3 ? 3 : v->zeros;
            if (v->head && !v->skip && !v->known) look(v); /* a short one that ends here */
            if (v->skip) {
                AS_HIT(skip_sync);
                v->len = v->nal;
            }
            else v->len -= z;
            v->nal = v->len;
            v->head = (int)z + 1;
            v->known = v->skip = 0;
            for (unsigned i = 0; i < z && v->len < v->room; i++) v->buf[v->len++] = 0;
            if (v->len < v->room) v->buf[v->len++] = 1;
            v->zeros = 0;
            continue;
        }
        v->zeros = b ? 0 : v->zeros + 1;
        if (v->skip || !v->head) {
            if (v->head || v->skip) continue;
            /* before the first start code: only its zeros are kept */
            AS_HIT(pre_start);
            if (b) v->len = 0;
            else if (v->len < 3) v->buf[v->len++] = 0;
            continue;
        }
        v->buf[v->len++] = b;
        if (!v->known) look(v);
        if (v->known == 1 + SEI_AFTER && v->picture && b == 0x80 && sei_length(v->buf + v->nal + v->head, v->len - v->nal - (size_t)v->head)) {
            AS_HIT(sei_picture_end);
            unit_out(v, v->len);
            v->nal = 0;
            v->head = v->known = 0;
        }
    }
}

void avatar_video_lost(avatar_video *v) {
    AS_HIT(video_lost);
    /* The NAL unit that is cut is of no use: a slice of it would be decoded wrongly */
    if (v->head && !v->skip) v->len = v->nal;
    else if (!v->head) v->len = v->nal = 0;
    v->hurt = v->skip = 1;
    v->known = 0;
    v->zeros = 0;
}

void avatar_video_flush(avatar_video *v) {
    AS_HIT(video_flush);
    if (v->head && !v->skip && !v->known) look(v);
    if (v->skip) v->len = v->nal;
    unit_out(v, v->len);
    v->len = v->nal = 0;
    v->head = v->known = v->skip = 0;
    v->zeros = 0;
}

/* ---- the OSD ---- */

void avatar_osd_init(avatar_osd *o) {
    memset(o, 0, sizeof *o);
    o->cols = 30, o->rows = 16;
}

static void put(walk_osd_screen *s, int row, int col, uint8_t c, uint8_t attr) {
    if (row < 0 || row >= WALK_OSD_ROWS || col < 0 || col >= WALK_OSD_COLS) return;
    s->cell[row][col] = c, s->attr[row][col] = attr;
}

/* A whole screen in one: 53, a counter, 0, then records of length, row, column, attribute, characters */
static int whole_screen(avatar_osd *o, const uint8_t *p, size_t n) {
    if (n < 3 || p[0] != 53) return 0;
    memset(&o->screen, 0, sizeof o->screen);
    for (size_t at = 3; at + 4 <= n;) {
        const size_t all = p[at];
        if (all < 4 || at + all > n) break;
        for (size_t k = 4; k < all; k++) put(&o->screen, p[at + 1], p[at + 2] + (int)k - 4, p[at + k], p[at + 3]);
        at += all;
    }
    return 1;
}

/* MSP DisplayPort as flight controllers send it: a screen is cleared, written and shown */
static int display_port(avatar_osd *o, const uint8_t *p, size_t n) {
    static const uint8_t k_grid[4][2] = { { 30, 16 }, { 50, 18 }, { 30, 16 }, { 60, 22 } };
    if (!n) return 0;
    switch (p[0]) {
    case 1: /* release */
    case 2: memset(&o->next, 0, sizeof o->next); return 0;
    case 3:
        if (n < 4) return 0;
        for (size_t k = 4; k < n && p[k]; k++) put(&o->next, p[1] + (WALK_OSD_ROWS - o->rows) / 2, p[2] + (int)k - 4 + (WALK_OSD_COLS - o->cols) / 2, p[k], p[3]);
        return 0;
    case 4: o->screen = o->next; return 1;
    case 5:
        if (n >= 3 && p[2] < 4) o->cols = k_grid[p[2]][0], o->rows = k_grid[p[2]][1];
        return 0;
    default: return 0;
    }
}

static uint8_t crc8(const uint8_t *p, size_t n) { /* polynomial 0xd5 */
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (uint8_t)(c << 1 ^ (c & 0x80 ? 0xd5 : 0));
    }
    return c;
}

/* What is in the buffer: 0: not all of a frame yet, else its length; -1: that is none. A frame has at most AVATAR_MSP_MAX + 9 bytes, the buffer's size: with a
 * longer length it is none, which shows at its 8th byte */
static int msp_length(const uint8_t *b, size_t n) {
    if (b[0] != '$' || (n > 1 && b[1] != 'X' && b[1] != 'M') || (n > 2 && b[2] != '>' && b[2] != '<')) return -1;
    if (n < 3) return 0;
    if (b[1] == 'M') return n < 5 || n < 6u + b[3] ? 0 : 6 + b[3];
    if (n < 8) return 0;
    const size_t size = (size_t)(b[6] | b[7] << 8);
    return size > AVATAR_MSP_MAX ? -1 : n < 9 + size ? 0 : (int)(9 + size);
}

int avatar_osd_push(avatar_osd *o, const uint8_t *p, size_t n) {
    int shown = 0;
    for (size_t k = 0; k < n; k++) {
        /* msp_length() ends a frame before the buffer does (test_osd_room); this holds should that ever change */
        if (o->len == sizeof o->buf) AS_HIT(osd_overrun), o->len = 0, o->bad++;
        o->buf[o->len++] = p[k];
        while (o->len) {
            const int all = msp_length(o->buf, o->len);
            size_t drop = (size_t)all;
            if (!all) break;
            int ok = 0;
            if (all > 0) {
                if (o->buf[1] == 'M') {
                    uint8_t x = 0;
                    for (int i = 3; i < all; i++) x ^= o->buf[i];
                    ok = !x;
                    if (ok && o->buf[4] == 182) {
                        const int got = display_port(o, o->buf + 5, o->buf[3]);
                        if (got) AS_HIT(osd_dp_show);
                        shown += got;
                    }
                } else {
                    ok = crc8(o->buf + 3, (size_t)all - 3) == 0;
                    if (ok && (o->buf[4] | o->buf[5] << 8) == 182) {
                        int got;
                        if (o->buf[8] == 53 && all > 9) {
                            got = whole_screen(o, o->buf + 8, (size_t)all - 9);
                            if (got) AS_HIT(osd_whole);
                        } else {
                            got = display_port(o, o->buf + 8, (size_t)all - 9);
                            if (got) AS_HIT(osd_dp_show);
                        }
                        shown += got;
                    }
                }
                if (!ok) AS_HIT(osd_bad);
                o->bad += !ok;
            }
            /* a frame may begin within what was taken for one */
            if (!ok) for (drop = 1; drop < o->len && o->buf[drop] != '$'; drop++) {}
            memmove(o->buf, o->buf + drop, o->len - drop);
            o->len -= drop;
        }
    }
    o->screens += (uint32_t)shown;
    return shown;
}

/* ---- the user area ---- */

static uint32_t le16(const uint8_t *p) { return (uint32_t)(p[0] | p[1] << 8); }
static uint32_t le32(const uint8_t *p) { return le16(p) | le16(p + 2) << 16; }
static uint32_t be16(const uint8_t *p) { return (uint32_t)(p[0] << 8 | p[1]); }
static uint32_t be32(const uint8_t *p) { return be16(p) << 16 | be16(p + 2); }

static void message(avatar_stream *s, const uint8_t *p, size_t n) {
    avatar_said *t = &s->said;
    if (p[0] == 0x01 && n >= 11) {
        t->state = p[2], t->goggles = be32(p + 3), t->vtx = be32(p + 7);
    } else if (p[0] == 0x04 && n >= 25) {
        const uint32_t w = le32(p + 9), h = le32(p + 13), f = le32(p + 17);
        if (w <= 8192 && h <= 8192 && f <= 1000) t->width = (int)w, t->height = (int)h, t->fps = (int)f;
        t->video_count = le32(p + n - 4);
    } else if (p[0] == 0x20 && n > 15 && p[1] == 0x42) {
        AS_HIT(msg_osd_embed);
        if (avatar_osd_push(&s->osd, p + 15, n - 15) && s->sink.osd) s->sink.osd(s->sink.ctx, &s->osd.screen);
    } else if (p[0] == 0x20 && n >= 15 + 41 && p[1] == 0x0e && p[15] == 0xfe) {
        const uint8_t *q = p + 15;
        t->battery_mv = (int32_t)(be16(q + 1) * 18162u / 1023u);
        t->temperature = ((int32_t)be16(q + 3) * 4825 - 777000) / 1000;
        t->standby = q[12] != 0, t->armed = q[13] != 0;
        t->up_khz = be32(q + 33), t->down_khz = be32(q + 37);
    }
}

/* Messages by their marks and sums, wherever they are: a part of the area may be missing (zeros) */
static void user_area(avatar_stream *s, const uint8_t *p, size_t n) {
    for (size_t at = 4; at + 8 <= n;) {
        if (p[at] != 0xff || p[at + 1] != 0x5a || p[at + 2] != 0x0f) { at++; continue; }
        const size_t len = le16(p + at + 3);
        uint32_t sum = 0;
        if ((uint8_t)(0xffu + 0x5au + 0x0fu + p[at + 3] + p[at + 4]) != p[at + 5] || !len || at + 8 + len > n) {
            AS_HIT(msg_bad);
            s->said.bad++, at++;
            continue;
        }
        for (size_t k = 0; k < len; k++) sum += p[at + 6 + k];
        if ((sum & 0xffffu) != le16(p + at + 6 + len)) {
            AS_HIT(msg_bad);
            s->said.bad++, at++;
            continue;
        }
        AS_HIT(msg_ok);
        s->said.messages++;
        message(s, p + at + 6, len);
        at += 8 + len;
    }
}

/* ---- blocks ---- */

static int part_good(const avatar_slot *b, int k) { return (b->good >> (2 * k) & 3u) == 3u; }
static int complete(const avatar_slot *b) { return b->full && b->good == (b->words_n == 64 ? ~0ull : (1ull << b->words_n) - 1u); }

int avatar_stream_init(avatar_stream *s, const walk_sink *sink) {
    memset(s, 0, sizeof *s);
    s->sink = *sink;
    s->wait = AVATAR_WAIT;
    s->said.armed = s->said.standby = -1;
    avatar_osd_init(&s->osd);
    return avatar_video_init(&s->video, sink);
}

void avatar_stream_free(avatar_stream *s) { avatar_video_free(&s->video); }

/* The block of number `next`, or that it is missing */
static void deliver(avatar_stream *s) {
    avatar_slot *b = &s->slot[s->next % AVATAR_SLOTS];
    if (!b->full) {
        AS_HIT(given_up);
        s->given_up++;
        avatar_video_lost(&s->video);
    } else {
        const int parts = b->words_n / 2, from = b->user, to = b->user + b->video;
        uint8_t user[AVATAR_PAYLOAD_MAX] = { 0 };
        if (!complete(b)) AS_HIT(incomplete);
        s->incomplete += !complete(b);
        for (int k = 0; k < parts && k * AVATAR_PART_BYTES < from; k++) if (part_good(b, k)) memcpy(user + k * AVATAR_PART_BYTES, b->data + k * AVATAR_PART + AVATAR_PART_HEAD, AVATAR_PART_BYTES);
        user_area(s, user, (size_t)from);
        for (int k = 0; k < parts; k++) {
            const int first = k * AVATAR_PART_BYTES, a = first > from ? first : from, e = first + AVATAR_PART_BYTES < to ? first + AVATAR_PART_BYTES : to;
            if (a >= e) continue;
            if (!part_good(b, k)) {
                AS_HIT(part_lost);
                avatar_video_lost(&s->video);
                continue;
            }
            avatar_video_push(&s->video, b->data + k * AVATAR_PART + AVATAR_PART_HEAD + a - first, (size_t)(e - a));
            s->video_bytes += (uint32_t)(e - a);
        }
        b->full = 0;
    }
    s->next++;
    s->stuck = 0;
}

static int ahead(const avatar_stream *s) { return (int8_t)(uint8_t)(s->newest - s->next); } /* -1: all that came is out */

/* Out with all that is complete, and with what was waited for long enough: `wait` numbers later ones came, or as many blocks that told no number */
static void run(avatar_stream *s) {
    while (ahead(s) >= 0 && (complete(&s->slot[s->next % AVATAR_SLOTS]) || ahead(s) >= s->wait || s->stuck > s->wait)) deliver(s);
}

/* What a block's parts say of it, on which they must agree. NULL: nothing */
static const uint8_t *header(const uint8_t *data, int words, uint64_t good) {
    const uint8_t *head = NULL;
    int agree = 1;
    for (int k = 0; k < words / 2; k++) {
        if ((good >> (2 * k) & 3u) != 3u) continue;
        const uint8_t *p = data + k * AVATAR_PART;
        if (!head) head = p;
        else agree &= !memcmp(head, p, AVATAR_PART_HEAD);
    }
    return head && agree && head[7] == 0x5a && be32(head + 3) / 32u + be16(head + 1) <= (uint32_t)(words / 2 * AVATAR_PART_BYTES) ? head : NULL;
}

static int most(int words) { return words > 2 * AVATAR_PARTS_MAX ? 2 * AVATAR_PARTS_MAX : words; }

/* `again`: it has nothing in it and its number may be that of a block before it: it says that there was such a block, and not what was in it */
static void take(avatar_stream *s, const uint8_t *data, int words, uint64_t good, int again) {
    s->blocks++;
    words = most(words);
    const uint8_t *head = header(data, words, good);
    if (!head) {
        AS_HIT(block_unread);
        s->unread++;
    }
    else if (again && !s->running) s->repeats++;
    else {
        const uint8_t seq = head[0];
        const uint32_t video = be16(head + 1), user = be32(head + 3) / 32u;
        int off = s->running ? (int8_t)(uint8_t)(seq - s->next) : 0;
        if (!s->running) s->running = 1, s->next = seq, s->newest = (uint8_t)(seq - 1);
        if (off < -16 || off >= AVATAR_SLOTS) {
            /* The VTX began anew, or much was lost. One such number may be anything, some in a row are not */
            s->strange = s->strange && abs((int8_t)(uint8_t)(seq - s->strange_at)) <= 8 ? s->strange + 1 : 1;
            s->strange_at = seq;
            if (s->strange < 3) return;
            while (ahead(s) >= 0) deliver(s);
            avatar_video_lost(&s->video);
            AS_HIT(resync);
            s->resyncs++;
            s->next = seq, s->newest = (uint8_t)(seq - 1), off = 0;
        }
        s->strange = 0;
        if (off < 0 || (again && s->slot[seq % AVATAR_SLOTS].full)) {
            AS_HIT(repeat);
            s->repeats++;
        } else if (again) {
            if ((int8_t)(uint8_t)(seq - s->newest) > 0) s->newest = seq;
        } else {
            avatar_slot *b = &s->slot[seq % AVATAR_SLOTS];
            if (b->full && b->words_n == words && b->user == user && b->video == video) {
                /* again: what was wrong may be right now */
                AS_HIT(repeat);
                s->repeats++;
                for (int w = 0; w < words; w++) if (good >> w & 1u) memcpy(b->data + w * (AVATAR_PART / 2), data + w * (AVATAR_PART / 2), AVATAR_PART / 2);
                b->good |= good;
            } else if (!b->full || !complete(b)) {
                b->full = 1, b->words_n = (uint8_t)words, b->good = good, b->user = (uint16_t)user, b->video = (uint16_t)video;
                memcpy(b->data, data, (size_t)words * (AVATAR_PART / 2));
            }
            if ((int8_t)(uint8_t)(seq - s->newest) > 0) s->newest = seq;
        }
    }
    if (!s->running) return;
    s->stuck++;
    run(s);
    if (ahead(s) < 0) s->stuck = 0;
}

void avatar_stream_block(avatar_stream *s, const uint8_t *data, int words, uint64_t good) { take(s, data, words, good, 0); }

void avatar_stream_burst(avatar_stream *s, const uint8_t *const data[4], const int words[4], const uint64_t good[4]) {
    /* The first three blocks of a burst have different numbers, and the fourth may have the third's; in a burst that only fills the time all four have the last
     * number of the burst before. Two numbers that differ show the one kind. Anything less may be the other. */
    int number[4], fills = 1;
    for (int k = 0; k < 4; k++) {
        const uint8_t *head = header(data[k], most(words[k]), good[k]);
        number[k] = head ? head[0] : -1;
        for (int i = 0; i < k; i++) if (number[k] >= 0 && number[i] >= 0 && number[i] != number[k]) fills = 0;
    }
    for (int k = 0; k < 4; k++) {
        const uint8_t *head = number[k] >= 0 ? header(data[k], most(words[k]), good[k]) : NULL;
        take(s, data[k], words[k], good[k], fills && head && !be16(head + 1) && be32(head + 3) < 32u);
    }
}

void avatar_stream_gap(avatar_stream *s) {
    if (!s->running) return;
    while (ahead(s) >= 0) deliver(s);
    avatar_video_lost(&s->video);
    s->running = s->strange = s->stuck = 0;
}

void avatar_stream_flush(avatar_stream *s) {
    while (s->running && ahead(s) >= 0) deliver(s);
    avatar_video_flush(&s->video);
}
