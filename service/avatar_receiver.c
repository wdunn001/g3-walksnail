/*
 * avatar_receiver.c: the reference receiver behind the shell's interface (walk_receiver.h): IQ of up to four antennas in, pictures and OSD out.
 *
 * It does all the work on the CPU it runs on, for tests and for recordings. Nothing here sends.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdlib.h>
#include <string.h>

#include "avatar_dsp.h"
#include "avatar_receiver_fuzz.h"
#include "avatar_rx.h"
#include "avatar_stream.h"
#include "walk_receiver.h"
#include "walk_stream.h"
#include "walk_track.h"

#ifdef AVATAR_RECEIVER_FUZZ_COUNTERS
static avatar_receiver_fuzz_hit g_rx_fuzz_hit;

void avatar_receiver_fuzz_hit_reset(void) { memset(&g_rx_fuzz_hit, 0, sizeof g_rx_fuzz_hit); }
const avatar_receiver_fuzz_hit *avatar_receiver_fuzz_hits(void) { return &g_rx_fuzz_hit; }
#define RX_HIT(F) (g_rx_fuzz_hit.F++)
#else
#define RX_HIT(F) ((void)0)
#endif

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
    int            ticks;             /* `tick` counts */
    int64_t        tick;              /* the timer as last seen, without its wrapping */
    int64_t        base;              /* the number of x's first sample, counted from the timer's 0 */
    int            end[AVATAR_ANTS];  /* samples there */
    int            from;              /* looked through up to here */
    int64_t        seen;              /* when the last burst came of which something was right, counted as `base` */
    /* a second's */
    uint64_t       samples;
    uint32_t       bytes, bursts;
    int            snr_db;
    uint32_t       how;               /* the last signal with right words, as WALK_DSP_* */
    uint32_t       dsp_words, dsp_right, dsp_pairs, dsp_passes; /* a second's, of the DSP */
    uint32_t       dsp_seq;           /* the DSP's burst that is being put together: its window, */
    int            dsp_there;         /* its blocks, a mask, */
    int            dsp_width;         /* and a block's words */
    int64_t        dsp_at;            /* its start signal, counted as `base` */
    uint64_t       dsp_good[AVATAR_BLOCKS];
    uint8_t        data[AVATAR_BLOCKS][AVATAR_BLOCK_BYTES_MAX];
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
    /* The DSP does not tell the noise: how many words were right, and how much work they were */
    if (rx->dsp_words) RX_HIT(tell_dsp);
    else RX_HIT(tell_snr);
    int quality = 4 * rx->snr_db;
    if (rx->dsp_words) {
        const uint64_t right = (uint64_t)rx->dsp_right * 100u / rx->dsp_words;
        const uint64_t pairs = rx->dsp_pairs ? rx->dsp_pairs : 1u;
        const uint64_t penalty = (uint64_t)rx->dsp_passes * 10u / pairs;
        const int64_t q = (int64_t)right - (int64_t)penalty;
        quality = q < -0x3fffffff ? -0x3fffffff : q > 0x3fffffff ? 0x3fffffff : (int)q;
    }
    const walk_telemetry t = {
        .linked = rx->bursts > 0,
        .kbps = (int32_t)((rx->stream.video_bytes - rx->bytes) * 8ull * (AVATAR_RATE_HZ / 1000) / rx->samples),
        .quality = !rx->bursts || quality < 0 ? 0 : quality > 100 ? 100 : quality,
        .armed = rx->stream.said.armed,
    };
    rx->sink.telemetry(rx->sink.ctx, &t);
    rx->samples = 0, rx->bursts = 0, rx->bytes = rx->stream.video_bytes;
    rx->dsp_words = rx->dsp_right = rx->dsp_pairs = rx->dsp_passes = 0;
}

/* A burst's four blocks, by whomever they were corrected. `at`: its start signal */
static void burst(radio_rx *rx, const uint8_t *const data[AVATAR_BLOCKS], const int words[AVATAR_BLOCKS], const uint64_t good[AVATAR_BLOCKS], int64_t at) {
    if (good[0] | good[1] | good[2] | good[3]) {
        if (at - rx->seen > (int64_t)AVATAR_GAP * PERIOD || at < rx->seen) avatar_stream_gap(&rx->stream);
        rx->seen = at;
        rx->bursts++;
    }
    avatar_stream_burst(&rx->stream, data, words, good);
}

static void dsp_over(radio_rx *rx) {
    const uint8_t *data[AVATAR_BLOCKS];
    int words[AVATAR_BLOCKS];
    if (!rx->dsp_there) return;
    if (rx->dsp_there == (1 << AVATAR_BLOCKS) - 1) RX_HIT(dsp_burst);
    else RX_HIT(dsp_part);
    for (int k = 0; k < AVATAR_BLOCKS; k++) {
        data[k] = rx->data[k], words[k] = rx->dsp_width;
        if (!(rx->dsp_there >> k & 1)) rx->dsp_good[k] = 0;
    }
    rx->dsp_there = 0;
    burst(rx, data, words, rx->dsp_good, rx->dsp_at);
}

/* The number of the sample at this time */
static int64_t place(radio_rx *rx, uint32_t tick) {
    if (!rx->ticks) rx->ticks = 1, rx->tick = tick;
    else rx->tick += (int32_t)(tick - (uint32_t)rx->tick);
    return (rx->tick * PER + TICKS / 2) / TICKS;
}

static void drop(radio_rx *rx, int n) {
    for (int a = 0; a < AVATAR_ANTS; a++) {
        const int left = rx->end[a] > n ? rx->end[a] - n : 0;
        if (left) memmove(rx->x[a], rx->x[a] + n, (size_t)left * sizeof *rx->x[a]);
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
        if (to <= rx->from) break;
        if (!avatar_find(x, ants, end, rx->from, to, &f)) {
            if (to > rx->from) rx->from = to;
            RX_HIT(work_no_find);
            break;
        }
        if (f.at + AVATAR_BURST + AFTER > end && !last) {
            if (f.at - 1024 > rx->from) rx->from = f.at - 1024;
            RX_HIT(work_wait);
            break;
        }
        const int good = avatar_receive(rx->burst, &rx->cfg, x, end, &f);
        if (good < 0) {
            rx->from = f.at + 1024;
            RX_HIT(work_fail);
            continue;
        }
        RX_HIT(work_ok);
        const uint8_t *data[AVATAR_BLOCKS];
        int words[AVATAR_BLOCKS];
        uint64_t right[AVATAR_BLOCKS];
        for (int k = 0; k < AVATAR_BLOCKS; k++) data[k] = rx->burst->block[k].data, words[k] = rx->burst->block[k].words, right[k] = rx->burst->block[k].good;
        burst(rx, data, words, right, rx->base + f.at);
        for (int k = 0; k < AVATAR_BLOCKS; k++) {
            const avatar_block *o = &rx->burst->block[k];
            if (!o->good) continue;
            rx->how = o->found < AVATAR_QPSK ? 0u : (uint32_t)(o->found - AVATAR_QPSK + 1) | (rx->burst->ports == 2 ? WALK_DSP_TWO | WALK_DSP_OFF((uint32_t)rx->burst->off) : 0u);
        }
        rx->snr_db = db(rx->burst->signal, rx->burst->noise);
        rx->from = f.at + AVATAR_BURST - 1024;
    }
    if (rx->from > AVATAR_QUIET) {
        RX_HIT(drop_quiet);
        drop(rx, rx->from - AVATAR_QUIET);
    }
    tell(rx);
}

static int radio_iq(void *ctx, const walk_iq *iq) {
    radio_rx *rx = ctx;
    if (iq->rate_hz != AVATAR_RATE_HZ || iq->antenna >= AVATAR_ANTS) {
        RX_HIT(iq_bad);
        return -1;
    }
    const int a = iq->antenna;
    int *end = &rx->end[a];
    /* its place by the timer: the antennas' blocks may come in any order, and some not at all */
    int64_t to = place(rx, iq->tick);
    dsp_over(rx);
    if (rx->begun && (to < rx->base - ROOM || to > rx->base + 2 * ROOM)) {
        RX_HIT(gap_restart);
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
        if (skip >= left) {
            RX_HIT(iq_late_whole);
            return 0;
        }
        RX_HIT(iq_late_part);
        from += 2 * skip, left -= (size_t)skip, to += (int64_t)skip;
    }
    while (left) {
        if (to - rx->base >= ROOM) {
            RX_HIT(iq_room);
            /* an antenna that has fallen silent must not hold up the others */
            for (int k = 0; k < AVATAR_ANTS; k++) if (rx->end[k] < ROOM / 2) rx->heard &= ~(1 << k);
            work(rx, 0);
            if (to - rx->base >= ROOM) drop(rx, (int)(to - rx->base - ROOM / 2));
            continue;
        }
        const int at = (int)(to - rx->base);
        if (at > *end) {
            RX_HIT(iq_gap_zero);
            memset(rx->x[a] + *end, 0, (size_t)(at - *end) * sizeof(avatar_ci16));
        }
        const size_t n = left < (size_t)(ROOM - at) ? left : (size_t)(ROOM - at);
        for (size_t k = 0; k < n; k++) rx->x[a][at + (int)k] = (avatar_ci16){ from[2 * k], from[2 * k + 1] };
        from += 2 * n, left -= n, to += (int64_t)n;
        *end = at + (int)n;
        rx->heard |= 1 << a;
    }
    work(rx, 0);
    return 0;
}

/* A block from the radio's DSP: corrected words, to where this file's own go */
static int radio_dsp(void *ctx, const walk_dsp_result *r) {
    radio_rx *rx = ctx;
    walk_rec b;
    if (r->type != WALK_DSP_AVATAR) {
        RX_HIT(dsp_type);
        return -1;
    }
    if (r->len < sizeof b) {
        RX_HIT(dsp_short);
        return -1;
    }
    memcpy(&b, r->data + r->len - sizeof b, sizeof b);
    const uint32_t bytes = walk_dsp_bytes(b.w[WALK_B_WHAT] >> 8 & 0xffu);
    if (!walk_rec_ok(&b, WALK_BLOCK_MAGIC)) {
        RX_HIT(dsp_magic);
        return -1;
    }
    if (!bytes) {
        RX_HIT(dsp_bytes);
        return -1;
    }
    if (r->len != bytes + sizeof b) {
        RX_HIT(dsp_len);
        return -1;
    }
    const int pairs = (int)(bytes / AVATAR_DSP_PAIR);
    const int k = (int)(b.w[WALK_B_WHAT] & 0xffu);
    if (k >= AVATAR_BLOCKS) {
        RX_HIT(dsp_block);
        return -1;
    }
    if (rx->dsp_there && (b.w[WALK_B_SEQ] != rx->dsp_seq || rx->dsp_there >> k)) dsp_over(rx);
    rx->dsp_seq = b.w[WALK_B_SEQ], rx->dsp_width = 2 * pairs;
    rx->dsp_at = place(rx, r->tick) + (int32_t)b.w[WALK_B_START];
    const uint64_t good = avatar_dsp_block(r->data, pairs, b.w[WALK_B_GOOD] | (uint64_t)b.w[WALK_B_GOOD_2] << 32, rx->data[k]);
    rx->dsp_good[k] = good;
    /* samples of before, if some come again, are not to be put behind these */
    if (rx->begun) restart(rx);
    rx->dsp_there |= 1 << k;
    if (k == AVATAR_BLOCKS - 1) dsp_over(rx);
    rx->dsp_words += (uint32_t)(2 * pairs), rx->dsp_right += (uint32_t)__builtin_popcountll(good);
    rx->dsp_pairs += (uint32_t)__builtin_popcount(b.w[WALK_B_DONE]), rx->dsp_passes += b.w[WALK_B_PASSES];
    rx->samples += WALK_PERIOD_256 / 256 / AVATAR_BLOCKS;
    RX_HIT(dsp_ok);
    tell(rx);
    return 0;
}

static uint32_t radio_how(void *ctx) {
    const uint32_t how = ((const radio_rx *)ctx)->how;
    if (how) RX_HIT(dsp_how);
    return how;
}

static void radio_flush(void *ctx) {
    radio_rx *rx = ctx;
    RX_HIT(flush_path);
    work(rx, 1);
    restart(rx);
    dsp_over(rx);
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
        .open = radio_open, .push_iq = radio_iq, .push_dsp = radio_dsp, .dsp_how = radio_how, .flush = radio_flush, .close = radio_close,
    };
    return &k;
}
