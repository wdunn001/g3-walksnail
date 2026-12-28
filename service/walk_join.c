/*
 * walk_join.c — the receiver process of a session: our firmware on the radio, tuned to the channel, what the radio's
 * receiver makes of it on the screen, and DJI's firmware back at the end. It receives only.
 *
 * No capture reaches the receiver yet: how IQ or DSP results come off the radio is the Avatar receiver's part.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_channels.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "walk_pipeline.h"

#define BW_22M4     5u      /* walk_bridge.h: 22.4 MS/s */
#define QUAD        0x1000u /* all four antennas */
#define POLL_MS     100
#define DEAF_POLLS  30      /* 3 s without an answer: the radio stopped */

static uint64_t mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

int cmd_join(int argc, char **argv) {
    int channel = 0, session = 0;
    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--channel=", 10)) channel = atoi(argv[i] + 10);
        else if (!strcmp(argv[i], "--session")) session = 1;
    }
    const int row = fpvos_ch_row(channel);
    if (row < 0) {
        fprintf(stderr, "join: no channel %d in the list\n", channel);
        return FPVOS_END_RADIO;
    }

    size_t ap_len = 0u, l1c_len = 0u;
    uint8_t *ap = fpvos_load_ap_image(&ap_len), *l1c = fpvos_load_l1c_image(&l1c_len);
    const s2_load_plan plan = { .ap = ap, .ap_len = ap_len, .l1c = l1c, .l1c_len = l1c_len };
    int code = ap && l1c && fpvos_radio_load(&plan, &g_stop) == 0 ? FPVOS_END_STOPPED : FPVOS_END_RADIO;
    free(ap);
    free(l1c);
    if (code == FPVOS_END_STOPPED && !g_stop && s2_bridge_tune_5g((uint32_t)FPVOS_CH[row].mhz, BW_22M4 | QUAD, NULL, 2000) != 0)
        code = FPVOS_END_RADIO;

    if (code == FPVOS_END_STOPPED && !g_stop) {
        fpvos_osd_link osd;
        const int osd_open = fpvos_osd_link_open(&osd, fpvos_run_root()) == 0;
        walk_pipeline pipe;
        walk_pipeline_init(&pipe, osd_open ? &osd : NULL, 0u, mono_us);
        const walk_sink sink = walk_pipeline_sink(&pipe);
        const walk_receiver_ops *ops = walk_receiver_radio();
        void *rx = ops->open(&sink);
        if (!rx) code = FPVOS_END_RADIO;
        printf("join: CH %d, %d MHz, receiver: %s\n", channel, FPVOS_CH[row].mhz, ops->name);
        if (session) fpvos_session_status("amber", "Listening", "No samples from the radio yet", "No samples", -1);
        for (int deaf = 0, n = 0; rx && !g_stop; n++) {
            struct fpvos_l1c_mbox mb;
            _Static_assert(sizeof mb <= 4096u, "one read");
            deaf = s2_bridge_read_shm(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof mb & ~3u, 500) == 0 && mb.magic == FPVOS_L1C_MAGIC ? 0 : deaf + 1;
            if (deaf >= DEAF_POLLS) {
                code = FPVOS_END_STREAM;
                break;
            }
            if (pipe.failed) {
                code = pipe.video ? FPVOS_END_SETTING : FPVOS_END_SCREEN;
                break;
            }
            if (osd_open && n % (1000 / POLL_MS) == 0) {
                const int shown = fpvos_osd_link_tick(&osd, pipe.last.kbps, pipe.last.quality);
                if (pipe.video) fpvos_video_show_ui(pipe.video, shown || session);
                if (pipe.last.armed >= 0) (void)fpvos_osd_link_armed(&osd, pipe.last.armed);
            }
            usleep(POLL_MS * 1000u);
        }
        if (rx) ops->close(rx);
        walk_pipeline_close(&pipe);
        if (osd_open) fpvos_osd_link_close(&osd);
    }
    if (fpvos_radio_stock() != 0) return FPVOS_END_RADIO;
    return g_stop ? FPVOS_END_STOPPED : code;
}
