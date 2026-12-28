/*
 * ap_dsp.h: part of ap_walksnail.c: the radio's DSP. It is started the first time that a plan asks for it, and then does a window's burst while the samples of the
 * same window go to the host, or without them (avatar_engine.h).
 *
 * The host chooses modulation, ports and antenna, and nothing else: all addresses are the contract's. Clock and reset as upstream's ap_fpvos.c has them.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AP_DSP_H
#define AP_DSP_H

#include "ap_copy.h"
#include "../../include/avatar_dsp_stage.h"
#include "../../include/avatar_fx.h"
#include "../../include/walk_stream.h"

#define DSP_WORD(at)        REG32((uint32_t)TG_S2DSP_DSP_DMEM_AXI + (at))
#define DSP_CTL             ((uint32_t)TG_S2DSP_DSP_CTL_BASE)
#define DSP_CRG             ((uint32_t)TG_S2DSP_DSP_CRG_BASE)
#define DSP_PMU             ((uint32_t)TG_S2DSP_DSP_PMU_BASE)
#define DSP_PMU_OPEN        0x00736867u
#define DSP_PLL_MULT        63u             /* DJI's own: 780 MHz */
#define DSP_BOOT_BB         (5u * BB_SUBFRAME)
#define DSP_TRIES           3u
#define DSP_SPARE           2048u           /* samples from a burst's last job to the next window: the last blocks go out in them */

static uint32_t stream_written(void);
static uint32_t dsp_place(void);
static uint32_t g_dsp_place;

static void dsp_samples(avatar_ci16 *to, uint32_t index, uint32_t n, uint32_t kind, uint32_t word) {
    const uint32_t src = (uint32_t)TG_S2DSP_IQ_RING_BASE + 8u * index + 4u * word;
    if (!kind) {
        copy_words((uint32_t)(uintptr_t)to, src, n);
        return;
    }
    /* to the second half of its place, and from there to all of it */
    const int8_t *from = (const int8_t *)to + 2u * n;
    copy_halves((uint32_t)(uintptr_t)from, src, n, kind - 1u);
    cm7_dmb();
    for (uint32_t k = 0u; k < n; k++) to[k] = (avatar_ci16){ (int16_t)(from[2u * k] * 16), (int16_t)(from[2u * k + 1u] * 16) };
}

#define ENG_PUT(at, v)      ((void)(DSP_WORD(at) = (v)))
#define ENG_GET(at)         DSP_WORD(at)
#define ENG_NOW()           stream_written()
#define ENG_PLACE()         dsp_place()
#define ENG_SAMPLES(to, index, n, kind, word) dsp_samples(to, index, n, kind, word)
#define ENG_SHARED(at)      ((volatile uint32_t *)(uintptr_t)(at))
#define ENG_BARRIER()       cm7_dsb()
#define ENG_CYCLES()        cm7_cycles()
#include "avatar_engine.h"

static engine g_eng;
static uint32_t g_dsp_is;      /* WALK_DSP_IS_* */
static uint32_t dsp_place(void) { return g_dsp_place; }

static void dsp_wr(uint32_t at, uint32_t v, uint32_t wait) {
    REG32(at) = v;
    cm7_dsb();
    if (!wait) return;
    for (const uint32_t t0 = bb_now(), c0 = cm7_cycles(); bb_since(t0) < 500u && (uint32_t)(cm7_cycles() - c0) < 40000u;) (void)s2_dwc3_poll(&g_usb);
}

static void dsp_clock(void) {
    dsp_wr(DSP_PMU + 0x08u, DSP_PMU_OPEN, 0u);
    const uint32_t pll = REG32(DSP_PMU + 0x20u);
    uint32_t want = pll | 1u << 24;
    if ((want & 0xfffu) < DSP_PLL_MULT) want = (want & ~0xfffu) | DSP_PLL_MULT;
    if (want != pll) dsp_wr(DSP_PMU + 0x20u, want & ~0x80000000u, 1u);
    for (const uint32_t t0 = bb_now(), c0 = cm7_cycles();
         !(REG32(DSP_PMU + 0x20u) & 0x80000000u) && bb_since(t0) < 2u * BB_SUBFRAME && (uint32_t)(cm7_cycles() - c0) < 1200000u;) (void)s2_dwc3_poll(&g_usb);
    dsp_wr(DSP_PMU + 0x114u, 0xf0001000u, 0u);
    dsp_wr(DSP_PMU + 0xfcu, 0x00c00080u, 0u);
    dsp_wr(DSP_PMU + 0x08u, 0u, 0u);
}

static int dsp_boot(void) {
    dsp_wr(DSP_CTL + 8u, 1u, 1u);       /* it stands still, */
    dsp_wr(DSP_CRG + 0x18u, 0x40u, 1u); /* in reset */
    dsp_wr(DSP_CRG + 0x1cu, 0x40u, 1u);
    dsp_clock();
    dsp_wr(DSP_CTL + 4u, avatar_stage_at(AVATAR_STAGE_BOOT), 0u);
    dsp_wr(DSP_CTL + 8u, 1u, 1u);
    dsp_wr(DSP_CRG + 0x90u, 3u, 1u);
    dsp_wr(DSP_CRG + 0x94u, 3u, 1u);
    DSP_WORD(AD_MB_MAGIC) = 0u;         /* its memory can be written once it is out of reset */
    DSP_WORD(AD_MB_OP) = 0u;
    cm7_dsb();
    dsp_wr(DSP_CTL + 8u, 0u, 1u);
    dsp_wr(DSP_CTL + 0xcu, 0x20u, 0u);
    cm7_isb();
    for (const uint32_t t0 = bb_now(), c0 = cm7_cycles();
         DSP_WORD(AD_MB_MAGIC) != (uint32_t)TG_S2DSP_DSP_MAGIC && bb_since(t0) < DSP_BOOT_BB && (uint32_t)(cm7_cycles() - c0) < 2500000u;) (void)s2_dwc3_poll(&g_usb);
    return DSP_WORD(AD_MB_MAGIC) == (uint32_t)TG_S2DSP_DSP_MAGIC;
}

/* Is all there that the loader was to bring? Some 30 ms, once */
static int dsp_staged(void) {
    const volatile avatar_dsp_stage *s = (const volatile avatar_dsp_stage *)(uintptr_t)AVATAR_STAGE_AT;
    if (s->magic != AVATAR_STAGE_MAGIC || s->check != avatar_stage_sum(0u, (const volatile uint32_t *)(uintptr_t)AVATAR_STAGE_AT, 15u)) return 0;
    for (int part = 0; part < AVATAR_STAGE_PARTS; part++) {
        const volatile uint32_t *w = (const volatile uint32_t *)(uintptr_t)avatar_stage_at(part);
        uint32_t sum = 0u;
        if (s->bytes[part] != avatar_stage_bytes(part)) return 0;
        for (uint32_t i = 0u, n = s->bytes[part] / 4u; i < n; i += 1024u) {
            sum = avatar_stage_sum(sum, w + i, n - i < 1024u ? n - i : 1024u);
            (void)s2_dwc3_poll(&g_usb);
        }
        if (sum != s->sum[part]) return 0;
    }
    return 1;
}

/* Nonzero: the DSP can be given work. It is started once only: a reset while one of its DMAs runs may hang the bus */
static int dsp_ready(void) {
    if (g_dsp_is == WALK_DSP_IS_UNUSED) {
        g_dsp_is = WALK_DSP_IS_ABSENT;
        if (dsp_staged()) {
            g_dsp_is = WALK_DSP_IS_DEAD;
            for (uint32_t n = 0u; n < DSP_TRIES && g_dsp_is != WALK_DSP_IS_ON; n++) if (dsp_boot()) g_dsp_is = WALK_DSP_IS_ON;
            engine_init(&g_eng);
        }
    }
    return g_dsp_is == WALK_DSP_IS_ON;
}

static void dsp_step(void) {
    if (g_dsp_is != WALK_DSP_IS_ON) return;
    (void)engine_step(&g_eng);
    if (g_eng.dead) g_dsp_is = WALK_DSP_IS_DEAD;
}

/* The burst of a window that begins at `at` */
static void dsp_window(uint32_t dsp, uint32_t at, uint32_t period, uint32_t seq, uint32_t wide, uint32_t place) {
    const engine_burst b = { .at = at, .until = walk_add(at, period - DSP_SPARE), .seq = seq, .dsp = dsp, .wide = wide };
    g_dsp_place = place;
    engine_begin(&g_eng, &b);
}

#endif /* AP_DSP_H */
