/*
 * walk_radio_sim.h — for tests: the AP firmware itself (dsp/m7/ap_walksnail.c) on plain memory, with a model of what is around it:
 * timer, sample ring that fills on its own, USB that takes time, L1C mailbox. Time passes only when the firmware looks at USB or
 * at its cycle counter, so every run is the same.
 *
 * The model is ours. It shows that the program fits it, not that the chip does. Its hard sides are on purpose: the DMA's write
 * address runs ahead of the memory, it moves in steps, and USB reads memory at the end of a transfer, not at its beginning.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_RADIO_SIM_H
#define WALK_RADIO_SIM_H

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

/* stand-ins for s2_crt0.h, s2_cm7.h and s2_dwc3.h */
#define FPVOS_S2_CM7_H
#define S2_CM7_H
#define FPVOS_S2_CRT0_H
#define S2_CRT0_H
#define S2_DWC3_H
#include "tg_walksnail_contract.h"
#define S2_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define S2_DWC3_BULK_TX_CAP 4096u
#define S2_DWC3_DMA_POOL_BASE ((uint32_t)TG_S2DSP_DWC3_DMA_POOL_BASE)

struct sim_dma { uint8_t bulk_rx_buf[20480], bulk_tx_buf[4096]; };
struct s2_dwc3_dev {
    struct sim_dma *dma;
    uint32_t configured, n_setups;
    volatile uint32_t ep1_out_busy, ep1_out_done, ep1_out_len, ep1_in_busy;
};

/* ---- the model ---- */

typedef void (*sim_air)(uint64_t sample, uint32_t n, uint8_t (*out)[8]); /* 8 bytes a sample, as the ring has them */
typedef void (*sim_host)(const uint8_t *data, size_t n);                 /* a USB transfer has ended at the host */

static void (*g_sim_l1c)(void); /* the L1C program itself, a pass of its loop (sitl/sitl_l1c.c). NULL: a radio that is tuned from the beginning */

static struct {
    uint64_t now;          /* samples since the timer was 0 */
    uint64_t written;
    uint32_t place;        /* the ring's index of sample 0 */
    uint32_t looks;        /* 1/64 samples a look costs */
    uint32_t part;
    uint32_t usb_bytes;    /* a sample's time, in 1/256 */
    uint32_t usb_start;    /* samples until a transfer begins */
    uint32_t copy;         /* samples a dsb behind a copy takes */
    int      stuck;        /* the host does not read */
    sim_air  air;
    sim_host host;
    struct { uint32_t at, len; uint64_t done; int on; } tx;
    uint8_t  urb[32768];
    size_t   fill;
    uint32_t transfers;
    uint8_t  out[256];     /* from the host, on its way */
    uint32_t out_len;
    uint64_t end;          /* samples: then sim_run() returns */
    uint64_t wake_at;      /* something the host does at that time */
    void   (*wake)(void);
    void   (*dsp)(void);   /* the DSP, if there is a model of it (avatar_dsp_model.h) */
    struct s2_dwc3_dev *dev;
    jmp_buf  back;
    uint32_t tuned[3];
} g_sim;

#define SIM_RING ((uint32_t)TG_S2DSP_IQ_RING_BASE)
#define SIM_LAG  96u        /* samples the write address is ahead of what is in memory */

static void sim_deliver(size_t n, int full) {
    if (n || !full) g_sim.host(g_sim.urb, n);
    g_sim.fill = 0;
}

static void sim_advance(uint32_t samples) {
    g_sim.now += samples;
    const uint64_t ready = g_sim.now - SIM_LAG;
    while (g_sim.written < ready) {
        static uint8_t some[1024][8];
        const uint32_t at = (uint32_t)((g_sim.written + g_sim.place) % 89600u);
        uint32_t n = ready - g_sim.written < 1024u ? (uint32_t)(ready - g_sim.written) : 1024u;
        if (n > 89600u - at) n = 89600u - at;
        g_sim.air(g_sim.written, n, some);
        memcpy((void *)(uintptr_t)(SIM_RING + 8u * at), some, 8u * n);
        g_sim.written += n;
    }
    S2_REG32(0x5002005cu) = SIM_RING + 8u * (uint32_t)((g_sim.now + g_sim.place) % 89600u / 16u * 16u);
    const uint64_t t = g_sim.now * 192u / 35u % (1024u * 122880u);
    S2_REG32(0x52000028u) = (uint32_t)(t / 122880u) << 20 | (uint32_t)(t % 122880u);
    if (g_sim.tx.on && !g_sim.stuck && g_sim.now >= g_sim.tx.done) {
        const uint8_t *from = (const uint8_t *)(uintptr_t)g_sim.tx.at;
        uint32_t left = g_sim.tx.len;
        g_sim.tx.on = 0;
        g_sim.dev->ep1_in_busy = 0u;
        g_sim.transfers++;
        while (left) {
            const size_t n = left < sizeof g_sim.urb - g_sim.fill ? left : sizeof g_sim.urb - g_sim.fill;
            memcpy(g_sim.urb + g_sim.fill, from, n);
            from += n, left -= (uint32_t)n, g_sim.fill += n;
            if (g_sim.fill == sizeof g_sim.urb) sim_deliver(sizeof g_sim.urb, 1);
        }
        if (g_sim.tx.len % 1024u) sim_deliver(g_sim.fill, 0);
    }
    if (g_sim_l1c) g_sim_l1c();
    if (g_sim.wake && g_sim.now >= g_sim.wake_at) {
        void (*const f)(void) = g_sim.wake;
        g_sim.wake = NULL;
        f();
    }
    if (g_sim.dsp) g_sim.dsp();
    if (g_sim.now >= g_sim.end) longjmp(g_sim.back, 1);
}
static void sim_look(void) {
    g_sim.part += g_sim.looks;
    const uint32_t n = g_sim.part / 64u;
    g_sim.part %= 64u;
    sim_advance(n);
}

/* What the host sends arrives with the firmware's next look */
static void sim_send_out(const void *p, uint32_t n) {
    assert(n <= sizeof g_sim.out && !g_sim.out_len);
    memcpy(g_sim.out, p, n);
    g_sim.out_len = n;
}

/* ---- what the firmware calls ---- */

static uint32_t g_cycles;
static inline void cm7_dsb(void) { if (g_sim.copy) sim_advance(g_sim.copy); }
static inline void cm7_isb(void) {}
static inline void cm7_dmb(void) {}
static inline void cm7_nop(void) {}
static inline uint32_t cm7_cycles(void) {
    sim_look();
    return g_cycles = (uint32_t)(g_sim.now * 416u * 10u / 224u);
}
static void cm7_dwt_init(void) {}
static void s2_ap_mpu_init_fpvos(void) {}
static int s2_dwc3_init(struct s2_dwc3_dev *d, uint32_t pool) {
    d->dma = (struct sim_dma *)(uintptr_t)pool;
    d->configured = 1u;
    g_sim.dev = d;
    return 0;
}
static int s2_dwc3_bulk_rx_arm(struct s2_dwc3_dev *d, uint32_t max) {
    if (d->ep1_out_busy) return -1;
    assert(max >= sizeof g_sim.out);
    d->ep1_out_busy = 1u;
    d->ep1_out_done = 0u;
    return 0;
}
static int s2_dwc3_bulk_tx_start(struct s2_dwc3_dev *d, uint32_t at, uint32_t len) {
    if (!d->configured || d->ep1_in_busy || !len) return -1;
    assert(!g_sim.tx.on && at % 4u == 0u);
    g_sim.tx.at = at, g_sim.tx.len = len, g_sim.tx.on = 1;
    g_sim.tx.done = g_sim.now + g_sim.usb_start + (uint64_t)len * 256u / g_sim.usb_bytes;
    d->ep1_in_busy = 1u;
    return 0;
}
static void s2_dwc3_bulk_tx_abort(struct s2_dwc3_dev *d) {
    g_sim.tx.on = 0;
    d->ep1_in_busy = 0u;
}
static uint32_t s2_dwc3_poll(struct s2_dwc3_dev *d) {
    sim_look();
    if (g_sim.out_len && d->ep1_out_busy) {
        memcpy(d->dma->bulk_rx_buf, g_sim.out, g_sim.out_len);
        d->ep1_out_len = g_sim.out_len;
        g_sim.out_len = 0;
        d->ep1_out_busy = 0u;
        d->ep1_out_done = 1u;
    }
    if (g_sim_l1c) return 0u;
    volatile uint32_t *mb = (volatile uint32_t *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (mb[4] != mb[9]) { /* the L1C's answer */
        g_sim.tuned[0] = mb[6], g_sim.tuned[1] = mb[7], g_sim.tuned[2] = mb[8];
        mb[12] = mb[6] < 0x10000u ? mb[6] : mb[6] / 1000u - 3186u;
        mb[13] = mb[6] < 0x10000u ? (mb[6] + 3186u) * 1000u + 500u : mb[6];
        mb[10] = 0u;
        mb[9] = mb[4];
    }
    return 0u;
}

#define main ap_main
#include "../dsp/m7/ap_walksnail.c"
#undef main

static void sim_map(uint32_t at, size_t len) {
    void *p = mmap((void *)(uintptr_t)at, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(p == (void *)(uintptr_t)at);
}

/* A radio that is tuned to four antennas at 22.4 MS/s */
static void sim_init(uint64_t now, uint32_t place, sim_air air, sim_host host) {
    static int mapped;
    if (!mapped++) {
        sim_map(0x50000000u, 0x100000u);
        sim_map(0x52000000u, 0x200000u);
        sim_map(0x61100000u, 0x100000u);
        if (!g_sim_l1c) sim_map(0x71200000u, 0x10000u);
        sim_map(0x73000000u, 0x400000u);
        sim_map(0x72000000u, 0x80000u);
        sim_map(0x40004000u, 0x1000u);
    }
    memset(&g_sim, 0, sizeof g_sim);
    memset((void *)(uintptr_t)SIM_RING, 0, 716800u);
    g_sim.now = g_sim.written = now;
    g_sim.place = place;
    g_sim.air = air;
    g_sim.host = host;
    g_sim.looks = 64u * 4u;                        /* 0.18 us */
    g_sim.usb_bytes = 256u * 350u / 22u;           /* 350 MB/s */
    g_sim.usb_start = 100u;
    memset(&g_usb, 0, sizeof g_usb);
    memset(&g_st, 0, sizeof g_st);
    g_sim.end = UINT64_MAX;
    if (g_sim_l1c) return;
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    memset((void *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL, 0, sizeof *mb);
    mb->magic = FPVOS_L1C_MAGIC;
    mb->state = FPVOS_L1C_STATE_RUNNING;
    mb->rate_mode = FPVOS_L1C_RATE_22M4;
    mb->ring_base = SIM_RING;
    mb->ring_len = 716800u;
    mb->ant_mask = 0x0fu;
    mb->center_khz = 5805000u;
}

/* Runs the firmware's main(), from its beginning, for so many samples */
static void sim_run(uint64_t samples) {
    g_sim.end = g_sim.now + samples;
    if (!setjmp(g_sim.back)) (void)ap_main();
}

#endif /* WALK_RADIO_SIM_H */
