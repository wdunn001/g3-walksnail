/*
 * avatar_rx_test.c: the reference receiver on made bursts (avatar_sim.h): every modulation and pilot layout, then one trouble at a time.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_ldpc.h"
#include "avatar_sim.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { LEN = 3000 + AVATAR_BURST + 1500 };
static avatar_ci16 *g_x[AVATAR_ANTS];
static cpx *g_out[2];
static avatar_burst g_b;
static int g_turned; /* bits corrected in the last burst */
static sim_rng g_rng = { 7, 0, 0 };
static const char *const k_mod[AVATAR_MODS] = { "BPSK x2", "BPSK", "QPSK", "16QAM", "64QAM" };

/* Receives one burst; returns the code words missing (all if there was no burst), and stops at a word that passes and is wrong */
static int once(const char *what, avatar_mod mod, int ports, const sim_path *p, const avatar_config *cfg) {
    static sim_burst s;
    s.mod = mod, s.ports = ports;
    sim_random(&s, &g_rng);
    sim_send(&s, &g_rng, g_out);
    sim_receive(p, ports, g_out, &g_rng, cfg->ants, g_x, LEN);
    const avatar_ci16 *const x[AVATAR_ANTS] = { g_x[0], g_x[1], g_x[2], g_x[3] };
    const int all = AVATAR_BLOCKS * avatar_mod_words(mod);
    avatar_found f;
    int good = -1;
    if (avatar_find(x, cfg->ants, LEN, 0, LEN, &f)) good = avatar_receive(&g_b, cfg, x, LEN, &f);
    if (good >= 0) {
        for (int k = 0; k < AVATAR_BLOCKS; k++) {
            for (int w = 0; w < g_b.block[k].words && g_b.block[k].found == (int)mod; w++) {
                if (g_b.block[k].good >> w & 1u) assert(!memcmp(g_b.block[k].data + w * 144, s.data[k] + w * 144, 144));
            }
        }
        g_turned = 0;
        for (int k = 0; k < AVATAR_BLOCKS; k++) g_turned += g_b.block[k].turned;
        printf("%-34s %-7s %d port(s): %3d of %d words; start %+d, metric %5d, layout %d, carrier %+.0f Hz, clock %+.1f ppm, by pilots %.1f dB\n", what, k_mod[mod], ports, good, all,
               g_b.lock.start - p->at, f.metric, g_b.ports, g_b.step * (AVATAR_RATE_HZ / 4294967296.0), -g_b.rate / 16777216.0 / AVATAR_SYM * 1e6,
               10 * log10((double)g_b.signal / (double)(g_b.noise + 1)));
        assert(g_b.block[0].found == (int)mod || good < all);
    } else printf("%-34s %-7s %d port(s): no burst\n", what, k_mod[mod], ports);
    return good < 0 ? all : all - good;
}

/* By its last bit or not at all */
static void test_clean(void) {
    const avatar_config cfg = avatar_config_usual(1);
    sim_path p;
    sim_path_plain(&p, 60);
    p.full = 32767;
    for (int mod = 0; mod < AVATAR_MODS; mod++) for (int ports = 1; ports <= 2; ports++) {
        assert(!once("clean", (avatar_mod)mod, ports, &p, &cfg));
        /* 8: all checks hold before anything is corrected. With the odd block row put one off, the data still comes out right, but only after the decoder has
         * changed 96 right parity bits of each word, for which it needs signal */
        assert(g_turned == 0);
        for (int k = 0; k < AVATAR_BLOCKS; k++) assert(g_b.block[k].failing == 0);
        for (int w = 0; w < avatar_mod_words((avatar_mod)mod); w++) {
            int16_t llr[AR8030_LDPC_N];
            uint8_t bits[AR8030_LDPC_N], odd[AR8030_LDPC_CHECKS] = { 0 };
            avatar_word_soft(&g_b, (avatar_mod)mod, w, llr);
            for (int i = 0; i < AR8030_LDPC_N; i++) bits[i] = llr[i] < 0;
            for (int row = 0; row < AR8030_LDPC_ROWS; row++) {
                memset(odd, 0, sizeof odd);
                memset(odd + row * AR8030_LDPC_Z, 1, AR8030_LDPC_Z);
                assert(ar8030_ldpc_syndrome(bits, odd, NULL) == (row == AVATAR_LDPC_INVERTED_ROW ? 0 : 2 * AR8030_LDPC_Z));
            }
            memset(odd, 0, sizeof odd);
            memset(odd + (AVATAR_LDPC_INVERTED_ROW - 1) * AR8030_LDPC_Z, 1, AR8030_LDPC_Z);
            int turned = 0;
            uint8_t out[AR8030_LDPC_N];
            /* (at 16QAM and 64QAM the weaker bits make it change others too, or give up) */
            if (avatar_mod_bits((avatar_mod)mod) <= 2) assert(!ar8030_ldpc_decode_word(llr, odd, 25, out, &turned) && !memcmp(out, bits, AR8030_LDPC_K) && turned == AR8030_LDPC_Z);
        }
    }
}

/* The start signal is what the receiver takes it for (14): then all of a single path's energy, but for the band's edges, is in one place. With one half of the
 * carriers turned over, the burst is found all the same, but the peak loses 4 dB and has slopes on both sides */
static void test_start_signs(void) {
    const avatar_config cfg = avatar_config_usual(1);
    sim_path p;
    sim_path_plain(&p, 30);
    assert(!once("start signal", AVATAR_QPSK, 1, &p, &cfg));
    printf("  peak %.0f times the mean\n", (double)g_b.lock.peak / g_b.lock.mean);
    assert(g_b.lock.peak > 600.0 * g_b.lock.mean);
}

/* A sender with the two-port layout that has one of the ports off (4.4) */
static void test_port_off(void) {
    const avatar_config cfg = avatar_config_usual(1);
    sim_path p;
    sim_path_plain(&p, 30);
    p.path[0].gain[0][1] = 0;
    assert(!once("port 1 off", AVATAR_QAM64, 2, &p, &cfg));
    assert(g_b.off == 2);
    sim_path_plain(&p, 30);
    p.path[0].gain[0][0] = 0;
    assert(!once("port 0 off", AVATAR_QAM16, 2, &p, &cfg));
    assert(g_b.off == 1);
}

static void test_troubles(void) {
    avatar_config cfg = avatar_config_usual(1);
    sim_path p;
    static const double hz[] = { -10500, -2000, 2000, 10500, 21000, -25000 };
    for (size_t i = 0; i < sizeof hz / sizeof hz[0]; i++) {
        sim_path_plain(&p, 26);
        p.carrier_hz = hz[i];
        assert(!once("carrier", AVATAR_QAM64, 1 + (int)i % 2, &p, &cfg));
    }
    for (int i = 0; i < 4; i++) {
        sim_path_plain(&p, 26);
        p.ppm = i % 2 ? 20 : -20, p.carrier_hz = p.ppm * 100;
        assert(!once("sample clock 20 ppm", AVATAR_QAM64, 1 + i / 2, &p, &cfg));
    }
    for (int i = 0; i < 2; i++) {
        sim_path_plain(&p, 28);
        p.paths = 2, p.part = 0.4;
        p.path[1].delay = 45, p.path[1].gain[0][0] = 0.6 * cexp(1.1 * I), p.path[1].gain[0][1] = 0.5;
        assert(!once("echo 2 us, -4 dB", AVATAR_QAM64, 1 + i, &p, &cfg));
        p.path[0].delay = 11, p.path[1].delay = 0; /* the weaker one first */
        assert(!once("echo before", AVATAR_QAM16, 1 + i, &p, &cfg));
    }
    sim_path_plain(&p, 26);
    p.level = 12;
    assert(!once("weak: 12 steps RMS", AVATAR_QAM16, 1, &p, &cfg));
    p.level = 700;
    assert(!once("loud: clips at 9 dB", AVATAR_QAM16, 1, &p, &cfg));
    p.level = 8000, p.full = 32767;
    assert(!once("16-bit samples", AVATAR_QAM64, 1, &p, &cfg));
    sim_path_plain(&p, 10);
    p.dc = 3;
    assert(!once("DC at 3 times the noise", AVATAR_QPSK, 1, &p, &cfg));
    sim_path_plain(&p, 27);
    p.phase_noise = 0.04;
    assert(!once("phase noise", AVATAR_QAM64, 1, &p, &cfg));
    /* near where they stop */
    sim_path_plain(&p, 3.2);
    p.carrier_hz = 1500;
    assert(!once("noise", AVATAR_QPSK, 1, &p, &cfg));
    sim_path_plain(&p, 9.5);
    assert(!once("noise", AVATAR_QAM16, 1, &p, &cfg));
    sim_path_plain(&p, 15.5);
    assert(!once("noise", AVATAR_QAM64, 1, &p, &cfg));
    sim_path_plain(&p, 4);
    assert(!once("noise", AVATAR_QPSK, 2, &p, &cfg));
}

static void test_antennas(void) {
    avatar_config cfg = avatar_config_usual(4);
    sim_path p;
    sim_path_plain(&p, 12);
    for (int a = 0; a < 4; a++) p.path[0].gain[a][0] = cexp(I * a), p.path[0].gain[a][1] = cexp(-2 * I * a);
    assert(!once("4 antennas", AVATAR_QAM64, 1, &p, &cfg));
    p.snr_db = 14;
    assert(!once("4 antennas", AVATAR_QAM64, 2, &p, &cfg));
    p.path[0].gain[1][0] = p.path[0].gain[1][1] = 0, p.loud[1] = 1e-3; /* not connected */
    p.loud[2] = 30;                                                     /* deaf */
    assert(!once("one dead, one deaf", AVATAR_QAM64, 2, &p, &cfg));
    assert(!once("one dead, one deaf", AVATAR_QAM64, 1, &p, &cfg));
}

/* A second antenna with 15 dB more noise must not hide the start signal from the first */
static void test_one_noisy(void) {
    avatar_config cfg = avatar_config_usual(2);
    sim_path p;
    sim_path_plain(&p, 4);
    p.loud[1] = 30;
    for (int k = 0; k < 4; k++) assert(!once("one antenna 15 dB worse", AVATAR_QPSK, 1, &p, &cfg));
}

/* Two paths, one coming nearer and one going away at 26 m/s: 9 symbols are too long to take the channel for a constant */
static void test_moving(void) {
    avatar_config cfg = avatar_config_usual(1);
    sim_path p;
    sim_path_plain(&p, 20);
    p.paths = 2;
    p.path[0].hz = 500, p.path[1].hz = -500, p.path[1].delay = 20, p.path[1].gain[0][0] = 0.4, p.path[1].gain[0][1] = 0.4 * I;
    assert(!once("moving", AVATAR_QAM64, 1, &p, &cfg));
    cfg.again = 0;
    assert(once("moving, one try", AVATAR_QAM64, 1, &p, &cfg));
}

/* Nothing found in noise, in a tone or in a burst's middle */
static void test_nothing(void) {
    const avatar_ci16 *const x[AVATAR_ANTS] = { g_x[0], g_x[1], g_x[2], g_x[3] };
    avatar_found f;
    int seen = 0;
    for (int n = 0; n < 20; n++) {
        for (int a = 0; a < 2; a++) for (int k = 0; k < LEN; k++) g_x[a][k] = (avatar_ci16){ (int16_t)(300 * sim_gauss(&g_rng)), (int16_t)(300 * sim_gauss(&g_rng)) };
        seen += avatar_find(x, 1 + n % 2, LEN, 0, LEN, &f);
    }
    assert(!seen);
    for (int k = 0; k < LEN; k++) g_x[0][k] = (avatar_ci16){ 700, -300 };
    assert(!avatar_find(x, 1, LEN, 0, LEN, &f));
    memset(g_x[0], 0, LEN * sizeof *g_x[0]);
    assert(!avatar_find(x, 1, LEN, 0, LEN, &f));
    static sim_burst s = { .mod = AVATAR_QPSK, .ports = 1 };
    sim_path p;
    sim_path_plain(&p, 30);
    p.at = 0;
    sim_send(&s, &g_rng, g_out); /* data all zeros: only the scrambler makes it change */
    sim_receive(&p, 1, g_out, &g_rng, 1, g_x, LEN);
    assert(!avatar_find(x, 1, LEN, 4096, LEN, &f));
    printf("nothing where there is nothing\n");
}

static void test_arithmetic(void) {
    double most = 0, worst = 0;
    for (int k = 0; k < 200000; k++) {
        const uint32_t a = (uint32_t)sim_byte(&g_rng) << 24 | (uint32_t)sim_byte(&g_rng) << 16 | (uint32_t)sim_byte(&g_rng) << 8;
        const avatar_ci16 u = avatar_unit(a);
        const double e = cabs(u.i + I * u.q - 32767 * cexp(I * a * (6.283185307179586 / 4294967296.0)));
        most = e > most ? e : most;
        const double r = pow(10, 8 * sim_uniform(&g_rng));
        const int32_t back = (int32_t)(avatar_angle((int64_t)(1e9 * r * cos(a * (6.283185307179586 / 4294967296.0))), (int64_t)(1e9 * r * sin(a * (6.283185307179586 / 4294967296.0)))) - a);
        worst = abs(back) > worst ? abs(back) : worst;
    }
    printf("a turn's error at most %.2f of 32767, an angle's %.0f of 2^32\n", most, worst);
    assert(most < 1.5 && worst < 1024);
    assert(avatar_angle(0, 0) == 0 && abs((int32_t)(avatar_angle(-5, 0) - 0x80000000u)) < 1024 && avatar_log2(1) == 0 && avatar_log2(0) == -1);
}

/* A silent block is no data, though zeros satisfy the checks of the plain code */
static void test_silence(void) {
    static avatar_ci16 none[LEN];
    const avatar_ci16 *const x[1] = { none };
    g_b.cfg = avatar_config_usual(1);
    avatar_lock_at(&g_b, x, LEN, 3000);
    assert(avatar_receive_locked(&g_b, x, LEN) == 0);
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (int a = 0; a < AVATAR_ANTS; a++) g_x[a] = calloc(LEN, sizeof **g_x);
    for (int q = 0; q < 2; q++) g_out[q] = calloc(AVATAR_BURST, sizeof **g_out);
    test_arithmetic();
    test_clean();
    test_start_signs();
    test_port_off();
    test_troubles();
    test_antennas();
    test_one_noisy();
    test_moving();
    test_silence();
    test_nothing();
    printf("avatar_rx_test: ok\n");
    return 0;
}
