/*
 * walk_pipeline.c — a receiver's output to the video plane and the OSD overlay (walk_pipeline.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "walk_pipeline.h"

#include <string.h>
#include <unistd.h>

#include "fpvos_sps.h"
#include "hevc_fuzz.h"

#ifdef HEVC_FUZZ_COUNTERS
static walk_pipeline_fuzz_hit g_wp_fuzz;

void walk_pipeline_fuzz_hit_reset(void) { memset(&g_wp_fuzz, 0, sizeof g_wp_fuzz); }
const walk_pipeline_fuzz_hit *walk_pipeline_fuzz_hits(void) { return &g_wp_fuzz; }
#define WP_HIT(F) (g_wp_fuzz.F++)
#else
#define WP_HIT(F) ((void)0)
#endif

/* The pictures the video plane takes: 720p and 1080p, at whatever rate they come (60 and 100 a second) */
static int shown_size(int w, int h) {
    return (w == 1280 && h == 720) || (w == 1920 && h == 1080);
}

static void on_au(void *ctx, const uint8_t *au, size_t len, int keyframe) {
    walk_pipeline *p = ctx;
    int w = 0, h = 0;
    const int sized = keyframe && fpvos_hevc_size(au, len, &w, &h);
    /* A decoder cannot be opened anew within a process: another size ends the receiver, the next one opens for it */
    if (p->video && sized && ((unsigned)w != p->width || (unsigned)h != p->height)) {
        WP_HIT(size_change_fail);
        p->failed = 1;
    }
    if (!p->video && !p->failed && sized && shown_size(w, h)) {
        p->video = fpvos_video_open(FPVOS_CODEC_HEVC, w, h, 1, 1);
        p->failed = !p->video;
        p->width = (unsigned)w;
        p->height = (unsigned)h;
        if (p->video) WP_HIT(video_open);
    }
    if (!p->video || p->failed) {
        WP_HIT(drop_idle);
        p->dropped++;
        return;
    }
    const uint64_t now = p->frame_us && p->next_pts ? p->next_pts : p->now_us();
    if (fpvos_video_submit_au(p->video, au, len, now) != 0) {
        WP_HIT(drop_submit_fail);
        p->dropped++;
        return;
    }
    WP_HIT(submit_ok);
    p->submitted++;
    p->next_pts = now + p->frame_us;
    if (p->frame_us) {
        WP_HIT(pace_sleep);
        usleep(p->frame_us);
    }
}

static void on_osd(void *ctx, const walk_osd_screen *s) {
    walk_pipeline *p = ctx;
    WP_HIT(osd_hook);
    if (p->osd) fpvos_osd_link_screen(p->osd, s);
}

static void on_telemetry(void *ctx, const walk_telemetry *t) {
    WP_HIT(telem_hook);
    ((walk_pipeline *)ctx)->last = *t;
}

void walk_pipeline_init(walk_pipeline *p, fpvos_osd_link *osd, uint32_t frame_us, uint64_t (*now_us)(void)) {
    memset(p, 0, sizeof *p);
    p->osd = osd;
    p->frame_us = frame_us;
    p->now_us = now_us;
    p->last.armed = -1;
}

walk_sink walk_pipeline_sink(walk_pipeline *p) {
    return (walk_sink){ .ctx = p, .access_unit = on_au, .osd = on_osd, .telemetry = on_telemetry };
}

void walk_pipeline_close(walk_pipeline *p) {
    if (p->video) fpvos_video_close(p->video);
    p->video = NULL;
}
