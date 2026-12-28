/*
 * s2_loader.h — Volatile Sparrow2 (C5) bootloader/LK staging and stock O4 recovery.
 *
 * Loads our own Cortex-M7 (AP/L1C) receive firmware into Sparrow2 RAM on DJI
 * Goggles 3 (zv902, fw 01.00.1600) without modifying /system, /vendor, or radio
 * flash. Every error path or exit restores DJI's stock O4 radio via
 * s2_radio_stock().
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_S2_LOADER_H
#define FPVOS_S2_LOADER_H

#include <stddef.h>
#include <stdint.h>

#include "walk_feed.h"

typedef struct {
    const uint8_t *ap;                /* AP M7 firmware @ 0x400 */
    size_t         ap_len;
    const uint8_t *l1c;               /* L1C M7 firmware @ 0x71000000 */
    size_t         l1c_len;
    /* For the DSP, to where avatar_dsp_stage.h says. boot NULL: none; the radio works without */
    const uint8_t *dsp_boot, *dsp_image, *dsp_tables;
} s2_load_plan;

typedef struct {
    uint32_t cur_nf;        /* L1C_RF_CUR_NF (low 16 bits = freq_mhz - 3186) */
    uint32_t meta;          /* settle_ms (from tune) */
    uint32_t rx_power[4];   /* RXDFE_POWER(0..3): mean I^2+Q^2 over last 1 ms */
    uint32_t rx_ticks[4];   /* RXDFE_TICKS(0..3): active 1 ms window counters */
    uint32_t search_br;     /* L1C_SEARCH_BR */
} s2_rx_stats;

/* The commands of walk_bridge.h */
int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms);
int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms); /* 0 Hz is 500 kHz above it */
int s2_bridge_tune_khz(uint32_t khz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms);     /* 0 Hz is there */
/* Both endpoints for walk_feed.h. While it is open, the two above cannot be used. */
int s2_bridge_port(walk_port *port);

/* Stop dji_sdrs_agent, reset Sparrow2, stage our firmware in its RAM, and start. Returns 0 on success. */
int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop_flag);

/* Reset Sparrow2 and restart DJI's stock dji_sdrs_agent (restores stock O4).
 * wait != 0 waits for the stock 2ca3:1020 USB device to re-enumerate. */
int s2_radio_stock(int wait);

#endif /* FPVOS_S2_LOADER_H */
