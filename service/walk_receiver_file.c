/*
 * walk_receiver_file.c — the receiver for a recorded file: Annex-B HEVC in any pieces, out one access unit at a time
 * (ITU-T H.265, 7.4.2.4.4: where one begins).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdlib.h>
#include <string.h>

#include "walk_receiver.h"

#define AU_MAX (4u << 20) /* a longer one is not video for this screen: dropped */

typedef struct {
    walk_sink sink;
    uint8_t  *buf;
    size_t    len, scanned;
    int       has_picture, keyframe, lost;
} file_rx;

static void out(file_rx *rx, size_t n) {
    if (n && rx->has_picture && !rx->lost) rx->sink.access_unit(rx->sink.ctx, rx->buf, n, rx->keyframe);
    memmove(rx->buf, rx->buf + n, rx->len - n);
    rx->len -= n;
    rx->scanned = rx->scanned > n ? rx->scanned - n : 0u;
    rx->has_picture = rx->keyframe = rx->lost = 0;
}

static void scan(file_rx *rx) {
    /* 6: the start code, the NAL header's two bytes and the first of the slice header */
    while (rx->scanned + 6u <= rx->len) {
        const uint8_t *p = rx->buf + rx->scanned;
        if (p[0] || p[1] || p[2] != 1u) {
            rx->scanned++;
            continue;
        }
        const unsigned type = (p[3] >> 1) & 63u;
        const int picture = type < 32u;
        const int begins = picture ? (p[5] & 0x80u) != 0u
                                   : (type >= 32u && type <= 35u) || type == 39u || (type >= 41u && type <= 44u) || (type >= 48u && type <= 55u);
        if (begins && rx->has_picture) {
            const size_t at = rx->scanned;
            out(rx, at && !rx->buf[at - 1u] ? at - 1u : at); /* a four byte start code */
            continue;
        }
        rx->has_picture |= picture;
        rx->keyframe |= type >= 16u && type <= 21u;
        rx->scanned += 3u;
    }
}

static void *file_open(const walk_sink *sink) {
    file_rx *rx = calloc(1, sizeof *rx);
    if (rx) rx->buf = malloc(AU_MAX);
    if (!rx || !rx->buf) {
        free(rx);
        return NULL;
    }
    rx->sink = *sink;
    return rx;
}

static int file_iq(void *ctx, const walk_iq *iq) { (void)ctx; (void)iq; return -1; }

static int file_dsp(void *ctx, const walk_dsp_result *r) {
    file_rx *rx = ctx;
    if (r->type != WALK_DSP_HEVC_BYTES) return -1;
    for (size_t at = 0; at < r->len;) {
        if (rx->len == AU_MAX) { /* keep what may be the head of the next start code */
            const size_t drop = AU_MAX - 8u;
            out(rx, drop);
            rx->lost = 1;
        }
        const size_t n = r->len - at < AU_MAX - rx->len ? r->len - at : AU_MAX - rx->len;
        memcpy(rx->buf + rx->len, r->data + at, n);
        rx->len += n;
        at += n;
        scan(rx);
    }
    return 0;
}

static void file_flush(void *ctx) {
    file_rx *rx = ctx;
    out(rx, rx->len);
    rx->scanned = 0;
}

static void file_close(void *ctx) {
    file_rx *rx = ctx;
    free(rx->buf);
    free(rx);
}

const walk_receiver_ops *walk_receiver_file(void) {
    static const walk_receiver_ops k = {
        .name = "file", .open = file_open, .push_iq = file_iq, .push_dsp = file_dsp, .flush = file_flush, .close = file_close,
    };
    return &k;
}
