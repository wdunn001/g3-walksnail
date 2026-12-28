/*
 * walk_gate_test.c — the gain control's window (dsp/m7/l1c_walksnail.c, include/walk_gain.h): the L1C program on plain memory, with a
 * front end whose power follows the gain steps that the program sets.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#define FPVOS_S2_CM7_H
#define S2_CM7_H
#define FPVOS_S2_CRT0_H
#define S2_CRT0_H
#define S2_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define S2_REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#define S2_REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))
#define CM7_SCB_CFSR   0xe000ed28u
#define CM7_SCB_HFSR   0xe000ed2cu
static inline void cm7_dsb(void) {}
static inline void cm7_isb(void) {}
static inline void cm7_dmb(void) {}
static inline void cm7_nop(void) {
    if (S2_REG32(0x48058100u) == 1u) S2_REG32(0x48058180u) = 1u;
}
static inline void cm7_wfi(void) {}

#define main l1c_main
#include "../dsp/m7/l1c_walksnail.c"
#undef main

static uint32_t g_now;                 /* number of the sample */
static double g_burst[4], g_other[4];  /* dB at the most gain, of the burst and of what lies between two */
static uint32_t g_at, g_len;           /* the burst */
static unsigned g_changes_in_burst;

static int in_burst(uint32_t at) { const int32_t d = walk_diff(at, g_at); return d >= 0 && d < (int32_t)g_len; }
/* The next n samples into the ring, 8 bits each, at the gains as they are now */
static void air(uint32_t n) {
    static uint32_t dice = 1u;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t at = walk_add(g_now, i);
        volatile int8_t *p = (volatile int8_t *)(uintptr_t)(0x732f0000u + 8u * (at % WALK_RING_SAMPLES));
        static double size[2][4];
        static uint8_t for_step[4] = { 255u, 255u, 255u, 255u };
        static double for_db[2][4];
        for (unsigned a = 0; a < 4u; a++) {
            const int in = in_burst(at);
            const double db = in ? g_burst[a] : g_other[a];
            if (for_step[a] != g_gain_idx[a]) for_step[a] = g_gain_idx[a], for_db[0][a] = for_db[1][a] = -1000;
            if (for_db[in][a] != db) for_db[in][a] = db, size[in][a] = sqrt(pow(10, (db - 2.0 * g_gain_idx[a]) / 10) / 2) / 16;
            for (unsigned k = 0; k < 2u; k++) {
                dice = dice * 1664525u + 1013904223u;
                const double v = ((dice >> 31) ? size[in][a] : -size[in][a]) + (dice >> 8 & 0xffffu) / 65536.0;
                p[2u * a + k] = (int8_t)(v > 127 ? 127 : v < -128 ? -128 : floor(v));
            }
        }
    }
    g_now = walk_add(g_now, n);
    S2_REG32(0x5002005cu) = 0x732f0000u + 8u * (g_now % WALK_RING_SAMPLES);
}

/* Windows of 31 chunks, a burst in each 5120 samples behind its beginning, for `n` periods */
static void fly(unsigned n, int windows) {
    for (unsigned k = 0; k < n; k++) {
        const uint32_t from = g_now;
        g_at = walk_add(from, 8192u + 5120u), g_len = 119296u;
        if (windows) {
            g_mbox.win_at = walk_add(from, 8192u), g_mbox.win_len = 31u * 4096u;
            g_mbox.win_seq = g_mbox.win_seq + 1u ? g_mbox.win_seq + 1u : 1u;
        }
        for (uint32_t s = 0; s < 160452u; s += 500u) {
            uint8_t before[4];
            memcpy(before, g_gain_idx, 4);
            gate_step(g_now);
            if (memcmp(before, g_gain_idx, 4) && in_burst(g_now)) g_changes_in_burst++;
            air(s + 500u < 160452u ? 500u : 160452u - s);
        }
    }
}

static double level(unsigned a) { return g_burst[a] - 2.0 * g_gain_idx[a]; }

static void map(uint32_t at, size_t len) {
    void *p = mmap((void *)(uintptr_t)at, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(p == (void *)(uintptr_t)at);
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    static const uint32_t p[] = { 5u, 1u, 9u, 3u };
    assert(walk_gain_middle(p, 4u) == 3u && walk_gain_middle(p, 3u) == 5u && walk_gain_middle(p, 1u) == 5u);

    map(0x40000000u, 0x100000u);
    map(0x48050000u, 0x20000u);
    map(0x50000000u, 0x100000u);
    map(0x52000000u, 0x200000u);
    map(0x73000000u, 0x400000u);
    map(0xe000e000u, 0x1000u);
    for (uint32_t port = 0; port < 2u; port++) S2_REG32(0x52008800u + port * 0x800u + 0x44u) = 6u;
    rfic_hw_power_reset();
    rfic_init_fem_defaults();
    g_mbox.afe_locked = (uint32_t)rfic_init_afe_clocks();
    assert(dispatch_cmd(FPVOS_L1C_CMD_TUNE, 5805000u, 0x0fu | FPVOS_L1C_RATE_22M4 << 8, (uint32_t)FPVOS_L1C_GAIN_DB_MAX) == FPVOS_L1C_OK);
    assert(g_agc_auto);
    g_now = WALK_STREAM_WRAP - 10u * 160452u; /* the timer wraps on the way */

    /* near, far and two in between; something 30 dB louder between the bursts does not count */
    const double burst[4] = { 95, 70, 58, 30 };
    for (unsigned a = 0; a < 4u; a++) g_burst[a] = burst[a], g_other[a] = burst[a] + 30;
    fly(60, 1);
    printf("levels %.0f %.0f %.0f %.0f dB at steps %u %u %u %u\n", level(0), level(1), level(2), level(3), g_gain_idx[0], g_gain_idx[1], g_gain_idx[2], g_gain_idx[3]);
    for (unsigned a = 0; a < 3u; a++) assert(level(a) >= 39 && level(a) <= 60);
    assert(g_gain_idx[3] == 0u); /* as much as there is */
    assert(!g_changes_in_burst);
    assert(g_mbox.gain_idx[0] == g_gain_idx[0]);

    /* steady: it stays */
    uint8_t before[4];
    memcpy(before, g_gain_idx, 4);
    fly(40, 1);
    assert(!memcmp(before, g_gain_idx, 4));

    /* silence and back: up it goes slowly, down fast */
    for (unsigned a = 0; a < 4u; a++) g_burst[a] = 20, g_other[a] = 20;
    fly(2, 1);
    assert(!memcmp(before, g_gain_idx, 4)); /* two missed bursts change nothing */
    fly(60, 1);
    assert(g_gain_idx[0] == 0u);
    g_burst[0] = 95;
    fly(1, 1);
    const unsigned one = g_gain_idx[0];
    assert(one >= 4u);
    fly(12, 1);
    printf("back at %.0f dB after 13 bursts, step %u\n", level(0), g_gain_idx[0]);
    assert(level(0) >= 39 && level(0) <= 60 && !g_changes_in_burst);

    /* while windows come, the other control keeps still; when they end, it is let go after a while */
    g_agc_hold_ticks = 0u;
    memcpy(before, g_gain_idx, 4);
    for (unsigned a = 0; a < 4u; a++) g_mbox.rx_power[a] = 5000000u;
    assert(g_gate.hold > 0u);
    for (unsigned k = 0; k < 14u; k++) agc_on_8ms_tick();
    assert(!memcmp(before, g_gain_idx, 4));
    for (unsigned k = 0; k < 14u; k++) agc_on_8ms_tick();
    assert(g_gain_idx[0] > before[0]);

    /* a fixed gain stays, whatever comes; and nonsense from the mailbox is not looked at */
    assert(dispatch_cmd(FPVOS_L1C_CMD_TUNE, 5805000u, 0x0fu | FPVOS_L1C_RATE_22M4 << 8, 10u) == FPVOS_L1C_OK);
    memcpy(before, g_gain_idx, 4);
    fly(10, 1);
    assert(!g_agc_auto && !memcmp(before, g_gain_idx, 4));
    g_agc_auto = 1;
    g_mbox.win_at = 0xffffffffu, g_mbox.win_len = 0xffffffffu, g_mbox.win_seq++;
    fly(2, 0);
    assert(!g_gate.open && !memcmp(before, g_gain_idx, 4));
    printf("walk_gate_test: OK\n");
    return 0;
}
