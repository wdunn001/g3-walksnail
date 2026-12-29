/*
 * avatar_receiver_test.c: a recorded HEVC stream on the air and back: cut into blocks, sent as bursts through noise, given to the receiver behind the shell's
 * interface in pieces, with an OSD screen beside it.
 *
 * avatar_receiver_test FILE.h265 [FILE.iq]: writes what one antenna got, interleaved 16-bit I and Q at 22.4 MS/s
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_sim.h"
#include "avatar_stream.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { PERIOD = 160452 };

/* 20983 bytes in 0.25 s and a bit: 640 kbit/s; 5 dB: 4 a dB */
static uint8_t g_v[1 << 20], g_got[1 << 20];
static size_t g_n, g_len, g_units, g_screens;
static walk_osd_screen g_screen;
static walk_telemetry g_best;
static void on_unit(void *c, const uint8_t *p, size_t n, int key) { (void)c, (void)key; memcpy(g_got + g_len, p, n), g_len += n, g_units++; }
static void on_osd(void *c, const walk_osd_screen *s) { (void)c; g_screen = *s, g_screens++; }
static void on_told(void *c, const walk_telemetry *t) { (void)c; if (t->linked) g_best = *t; }

static size_t osd_message(uint8_t *to) {
    uint8_t m[15 + 40] = { 0x20, 0x42, 0xff, 0x5a, 0 };
    const uint8_t whole[] = { '$', 'X', '>', 0, 182, 0, 9, 0, 53, 1, 0, 6, 3, 4, 2, 'O', 'K' };
    size_t n = sizeof whole;
    uint8_t crc = 0;
    memcpy(m + 15, whole, n);
    for (size_t i = 3; i < n; i++) for (int k = 7; k >= 0; k--) crc = (uint8_t)(crc << 1 ^ (((crc >> 7) ^ (whole[i] >> k & 1)) ? 0xd5 : 0));
    m[15 + n++] = crc, n += 15;
    uint32_t sum = 0;
    for (size_t i = 0; i < n; i++) sum += m[i];
    const uint8_t h[10] = { 0, 0, 0, 0, 0xff, 0x5a, 0x0f, (uint8_t)n, 0, (uint8_t)(0xff + 0x5a + 0x0f + n) };
    memcpy(to, h, 10), memcpy(to + 10, m, n);
    to[10 + n] = (uint8_t)sum, to[11 + n] = (uint8_t)(sum >> 8);
    return n + 12;
}

typedef struct { avatar_mod mod; int ports, ants, silent, least; double snr; const char *iq; double hz; } trial; /* hz: the carrier's offset, 0: 1200 */

static void run(const trial *t) {
    static cpx *out[2];
    static avatar_ci16 *x[AVATAR_ANTS];
    for (int q = 0; q < 2 && !out[q]; q++) out[q] = calloc(AVATAR_BURST, sizeof **out);
    for (int a = 0; a < AVATAR_ANTS && !x[a]; a++) x[a] = calloc(PERIOD, sizeof **x);
    sim_rng rng = { 99, 0, 0 };
    g_len = g_units = g_screens = 0;
    memset(&g_best, 0, sizeof g_best);
    const walk_sink sink = { .access_unit = on_unit, .osd = on_osd, .telemetry = on_told };
    const walk_receiver_ops *ops = walk_receiver_radio();
    void *rx = ops->open(&sink);
    assert(rx && ops->want.rate_hz == AVATAR_RATE_HZ);
    FILE *f = t->iq ? fopen(t->iq, "wb") : NULL;
    const size_t room = (size_t)avatar_mod_words(t->mod) * 140;
    size_t at = 0;
    uint8_t seq = 77;
    uint64_t sample = 4294967296ull * 35 / 192 - 3 * PERIOD; /* the timer wraps on the way */
    int bursts = 0;
    for (; at < g_n || bursts < t->least; bursts++) {
        static sim_burst b;
        memset(&b, 0, sizeof b);
        b.mod = t->mod, b.ports = t->ports;
        for (int k = 0; k < AVATAR_BLOCKS; k++, seq++) {
            uint8_t pay[AVATAR_PAYLOAD_MAX] = { 0 };
            const size_t un = k == 1 ? osd_message(pay) : 0, vn = g_n - at < room - un ? g_n - at : room - un;
            memcpy(pay + un, g_v + at, vn);
            at += vn;
            for (size_t p = 0; p < room / 280; p++) {
                const uint32_t u = (uint32_t)un * 32;
                const uint8_t head[8] = { seq, (uint8_t)(vn >> 8), (uint8_t)vn, (uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u, 0x5a };
                memcpy(b.data[k] + 288 * p, head, 8), memcpy(b.data[k] + 288 * p + 8, pay + 280 * p, 280);
            }
        }
        sim_send(&b, &rng, out);
        sim_path way;
        sim_path_plain(&way, t->snr);
        way.at = 30000 + bursts, way.carrier_hz = t->hz != 0 ? t->hz : 1200, way.ppm = 3, way.part = 0.3;
        for (int a = 0; a < t->ants; a++) way.path[0].gain[a][0] = cexp(I * (a + bursts)), way.path[0].gain[a][1] = cexp(I * (a + bursts + 1.5 - 0.3 * a)); /* never against each other: that would take the start signal away */
        sim_receive(&way, t->ports, out, &rng, t->ants, x, PERIOD);
        if (f) assert(fwrite(x[0], sizeof **x, PERIOD, f) == PERIOD);
        for (int from = 0; from < PERIOD;) {
            const int n = PERIOD - from < 22400 ? PERIOD - from : 22400;
            for (int a = 0; a < t->ants; a++) {
                if (a == t->silent && bursts > 1) continue;
                const walk_iq iq = { .iq = &x[a][from].i, .samples = (size_t)n, .rate_hz = AVATAR_RATE_HZ, .tick = (uint32_t)((sample + (uint64_t)from) * 192 / 35), .antenna = (uint8_t)a };
                assert(!ops->push_iq(rx, &iq));
            }
            from += n;
        }
        sample += PERIOD;
    }
    ops->flush(rx);
    printf("%d bits a tone, %d port(s), %d antenna(s)%s, %.1f dB: %d bursts, %zu of %zu bytes, %zu pictures, %zu screens, %d kbit/s, quality %d\n", avatar_mod_bits(t->mod), t->ports, t->ants,
           t->silent >= 0 ? ", one falls silent" : "", t->snr, bursts, g_len, g_n, g_units, g_screens, (int)g_best.kbps, (int)g_best.quality);
    assert(g_len == g_n && !memcmp(g_got, g_v, g_n));
    assert(g_screens == (size_t)bursts && g_screen.cell[3][4] == 'O' && g_screen.attr[3][5] == 2);
    if (t->least > 40) assert(g_best.linked && g_best.armed == -1 && g_best.kbps > 300 && g_best.kbps < 900 && g_best.quality >= 15 && g_best.quality <= 30);
    ops->close(rx);
    if (f) fclose(f);
}

int main(int argc, char **argv) {
    assert(argc > 1);
    setvbuf(stdout, NULL, _IOLBF, 0);
    FILE *f = fopen(argv[1], "rb");
    assert(f);
    g_n = fread(g_v, 1, sizeof g_v, f);
    fclose(f);
    const trial k[] = {
        { AVATAR_QPSK, 1, 1, -1, 45, 5, argc > 2 ? argv[2] : NULL, 0 }, { AVATAR_QPSK, 2, 1, -1, 6, 5, NULL, 0 }, { AVATAR_QAM16, 1, 2, -1, 6, 9, NULL, 0 }, { AVATAR_QAM64, 2, 4, -1, 6, 14, NULL, 0 },
        { AVATAR_QPSK, 1, 2, 1, 8, 6, NULL, 0 },
        /* 12 ppm at 5.8 GHz: two crystals that are off by 6 each */
        { AVATAR_QPSK, 1, 1, -1, 6, 5, NULL, 70000 }, { AVATAR_QAM64, 1, 1, -1, 6, 16, NULL, -70000 },
    };
    for (size_t i = 0; i < sizeof k / sizeof k[0]; i++) run(&k[i]);
    printf("avatar_receiver_test: ok\n");
    return 0;
}
