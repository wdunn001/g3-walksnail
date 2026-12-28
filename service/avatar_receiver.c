/*
 * avatar_receiver.c: the reference receiver behind the shell's interface (walk_receiver.h): IQ of up to four antennas in, pictures and OSD out.
 *
 * It does all the work on the CPU it runs on, for tests and for recordings. Nothing here sends.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdlib.h>
#include <string.h>

#include "avatar_rx.h"
#include "avatar_stream.h"
#include "walk_receiver.h"

enum {
    ROOM = 3 * AVATAR_BURST,          /* samples kept of each antenna */
    AFTER = 256,                      /* and wanted behind a burst */
    PERIOD = 160452,                  /* from burst to burst */
    TICKS = 192, PER = 35             /* 192 ticks of the 122.88 MHz timer are 35 samples */
};

typedef struct {
    walk_sink      sink;
    avatar_stream  stream;
    avatar_config  cfg;
    avatar_burst  *burst;
    avatar_ci16   *x[AVATAR_ANTS];
    int            heard;             /* antennas, a mask */
    int            begun;
    int64_t        tick;              /* the timer as last seen, without its wrapping */
    int64_t        base;              /* the number of x's first sample, counted from the timer's 0 */
    int            end[AVATAR_ANTS];  /* samples there */
    int            from;              /* looked through up to here */
    int64_t        seen;              /* when the last burst came of which something was right, counted as `base` */
    /* a second's */
    uint64_t       samples;
    uint32_t       bytes, bursts;
    int            snr_db;
} radio_rx;

static void restart(radio_rx *rx) {
    memset(rx->end, 0, sizeof rx->end);
    rx->heard = rx->begun = rx->from = 0;
}

static void *radio_open(const walk_sink *sink) {
    radio_rx *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    (void)avatar_phy_get();
    rx->sink = *sink;
    rx->burst = malloc(sizeof *rx->burst);
    int ok = rx->burst != NULL;
    for (int a = 0; a < AVATAR_ANTS; a++) ok &= (rx->x[a] = calloc(ROOM, sizeof *rx->x[a])) != NULL;
    ok &= avatar_stream_init(&rx->stream, sink) == 0;
    if (ok) return rx;
    for (int a = 0; a < AVATAR_ANTS; a++) free(rx->x[a]);
    free(rx->burst);
    avatar_stream_free(&rx->stream);
    free(rx);
    return NULL;
}

/* 10 log10 of a ratio, whole dB */
static int db(uint64_t a, uint64_t b) {
    if (!b) b = 1;
    int n = 0;
    while (n < 40 && a / 5 >= b / 4) b += b / 4 + (b < 4), n++; /* a step of 5/4 is 0.97 dB */
    return n;
}

static void tell(radio_rx *rx) {
    if (rx->samples < AVATAR_RATE_HZ / 4 || !rx->sink.telemetry) return;
    const int quality = 4 * rx->snr_db;
    const walk_telemetry t = {
        .linked = rx->bursts > 0,
        .kbps = (int32_t)((rx->stream.video_bytes - rx->bytes) * 8ull * (AVATAR_RATE_HZ / 1000) / rx->samples),
        .quality = !rx->bursts ? 0 : quality > 100 ? 100 : quality,
        .armed = rx->stream.said.armed,
    };
    rx->sink.telemetry(rx->sink.ctx, &t);
    rx->samples = 0, rx->bursts = 0, rx->bytes = rx->stream.video_bytes;
}

static void drop(radio_rx *rx, int n) {
    for (int a = 0; a < AVATAR_ANTS; a++) {
        const int left = rx->end[a] > n ? rx->end[a] - n : 0;
        memmove(rx->x[a], rx->x[a] + n, (size_t)left * sizeof *rx->x[a]);
        rx->end[a] = left;
    }
    rx->from = rx->from > n ? rx->from - n : 0;
    rx->base += n;
    rx->samples += (uint64_t)n;
}

/* All that can be done with what is there. `last`: no more comes */
static void work(radio_rx *rx, int last) {
    const avatar_ci16 *x[AVATAR_ANTS];
    int ants = 0, end = ROOM;
    for (int a = 0; a < AVATAR_ANTS; a++) {
        if (!(rx->heard >> a & 1)) continue;
        x[ants++] = rx->x[a];
        end = rx->end[a] < end ? rx->end[a] : end;
    }
    if (!ants) return;
    rx->cfg = avatar_config_usual(ants);
    rx->cfg.whole = 3; /* carriers up to 76 kHz off, 13 ppm. The usual 33 kHz are too few for two devices with crystals of their own */
    for (;;) {
        avatar_found f;
        /* the search sees a start signal's best place only with some of what follows it */
        const int to = end - AVATAR_START - 4096;
        if (to <= rx->from || !avatar_find(x, ants, end, rx->from, to, &f)) {
            if (to > rx->from) rx->from = to;
            break;
        }
        if (f.at + AVATAR_BURST + AFTER > end && !last) {
            if (f.at - 1024 > rx->from) rx->from = f.at - 1024;
            break;
        }
        const int good = avatar_receive(rx->burst, &rx->cfg, x, end, &f);
        if (good < 0) {
            rx->from = f.at + 1024;
            continue;
        }
        if (good > 0) {
            const int64_t now = rx->base + f.at;
            if (now - rx->seen > (int64_t)AVATAR_GAP * PERIOD || now < rx->seen) avatar_stream_gap(&rx->stream);
            rx->seen = now;
        }
        const uint8_t *data[AVATAR_BLOCKS];
        int words[AVATAR_BLOCKS];
        uint64_t right[AVATAR_BLOCKS];
        for (int k = 0; k < AVATAR_BLOCKS; k++) data[k] = rx->burst->block[k].data, words[k] = rx->burst->block[k].words, right[k] = rx->burst->block[k].good;
        avatar_stream_burst(&rx->stream, data, words, right);
        rx->bursts += good > 0;
        rx->snr_db = db(rx->burst->signal, rx->burst->noise);
        rx->from = f.at + AVATAR_BURST - 1024;
    }
    if (rx->from > AVATAR_QUIET) drop(rx, rx->from - AVATAR_QUIET);
    tell(rx);
}

static int radio_iq(void *ctx, const walk_iq *iq) {
    radio_rx *rx = ctx;
    if (iq->rate_hz != AVATAR_RATE_HZ || iq->antenna >= AVATAR_ANTS) return -1;
    const int a = iq->antenna;
    int *end = &rx->end[a];
    /* its place by the timer: the antennas' blocks may come in any order, and some not at all */
    if (!rx->begun) rx->tick = iq->tick;
    else rx->tick += (int32_t)(iq->tick - (uint32_t)rx->tick);
    int64_t to = (rx->tick * PER + TICKS / 2) / TICKS;
    if (rx->begun && (to < rx->base - ROOM || to > rx->base + 2 * ROOM)) {
        work(rx, 1); /* a long gap */
        restart(rx);
    }
    if (!rx->begun) rx->begun = 1, rx->base = to;
    rx->heard |= 1 << a;
    if (to - rx->base - *end == 1 || to - rx->base - *end == -1) to = rx->base + *end; /* a tick is less than a sample: rounding */
    const int16_t *from = iq->iq;
    size_t left = iq->samples;
    if (to < rx->base + *end) { /* came before, or is gone */
        const uint64_t skip = (uint64_t)(rx->base + *end - to);
        if (skip >= left) return 0;
        from += 2 * skip, left -= (size_t)skip, to += (int64_t)skip;
    }
    while (left) {
        if (to - rx->base >= ROOM) {
            /* an antenna that has fallen silent must not hold up the others */
            for (int k = 0; k < AVATAR_ANTS; k++) if (rx->end[k] < ROOM / 2) rx->heard &= ~(1 << k);
            work(rx, 0);
            if (to - rx->base >= ROOM) drop(rx, (int)(to - rx->base - ROOM / 2));
            continue;
        }
        const int at = (int)(to - rx->base);
        if (at > *end) memset(rx->x[a] + *end, 0, (size_t)(at - *end) * sizeof(avatar_ci16));
        const size_t n = left < (size_t)(ROOM - at) ? left : (size_t)(ROOM - at);
        for (size_t k = 0; k < n; k++) rx->x[a][at + (int)k] = (avatar_ci16){ from[2 * k], from[2 * k + 1] };
        from += 2 * n, left -= n, to += (int64_t)n;
        *end = at + (int)n;
        rx->heard |= 1 << a;
    }
    work(rx, 0);
    return 0;
}

static int radio_dsp(void *ctx, const walk_dsp_result *r) {
    (void)ctx, (void)r;
    return -1;
}

static void radio_flush(void *ctx) {
    radio_rx *rx = ctx;
    work(rx, 1);
    restart(rx);
    avatar_stream_flush(&rx->stream);
}

static void radio_close(void *ctx) {
    radio_rx *rx = ctx;
    for (int a = 0; a < AVATAR_ANTS; a++) free(rx->x[a]);
    free(rx->burst);
    avatar_stream_free(&rx->stream);
    free(rx);
}

const walk_receiver_ops *walk_receiver_radio(void) {
    static const walk_receiver_ops k = {
        .name = "avatar", .want = { .rate_hz = AVATAR_RATE_HZ, .antennas = (1u << AVATAR_ANTS) - 1u },
        .open = radio_open, .push_iq = radio_iq, .push_dsp = radio_dsp, .flush = radio_flush, .close = radio_close,
    };
    return &k;
}
