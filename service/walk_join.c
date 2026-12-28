/*
 * walk_join.c — the receiver process of a session: our firmware on the radio, tuned to the channel, what the radio's
 * receiver makes of it on the screen, and DJI's firmware back at the end. It receives only.
 *
 * Samples come in windows, one for each burst (walk_feed.h); the receiver decodes them here, on one core. That core is far too slow
 * for it (docs/link.md): most windows are dropped, and no steady picture can come. `record` writes windows to a file, `decode` reads one.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_channels.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "walk_bridge.h"
#include "walk_feed.h"
#include "walk_pipeline.h"
#include "walk_record.h"

#define BW_22M4     5u      /* walk_bridge.h: 22.4 MS/s */
#define DEAF_MS     3000    /* without a window: the radio stopped */
#define KEEP        3u      /* windows that may wait for the receiver. More would only make the picture late */

static uint64_t mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* Our firmware on the radio, tuned so that a channel's centre is 0 Hz: the video has no carrier there */
static int radio_begin(uint32_t khz, uint32_t mode) {
    size_t ap_len = 0u, l1c_len = 0u;
    uint8_t *ap = fpvos_load_ap_image(&ap_len), *l1c = fpvos_load_l1c_image(&l1c_len);
    const s2_load_plan plan = { .ap = ap, .ap_len = ap_len, .l1c = l1c, .l1c_len = l1c_len };
    int ok = ap && l1c && fpvos_radio_load(&plan, &g_stop) == 0;
    free(ap);
    free(l1c);
    if (ok && !g_stop) ok = s2_bridge_tune_khz(khz, BW_22M4 | mode, NULL, 2000) == 0;
    return ok ? 0 : -1;
}

static void tell(const walk_link *l, walk_feed *feed, const walk_pipeline *pipe, unsigned most_us) {
    walk_feed_stats s;
    walk_feed_stats_get(feed, &s);
    printf("join: %s, windows %u, bursts %u, %d kbit/s, quality %d, %u us at most for one, lost %u, dropped %u, cut %u, skipped %u\n",
           walk_track_locked(&l->track) ? "locked" : "looking", s.windows, l->bursts, (int)pipe->last.kbps, (int)pipe->last.quality, most_us, s.lost, s.dropped, s.cut, s.skipped);
}

int cmd_join(int argc, char **argv) {
    int channel = 0, session = 0;
    uint32_t format = WALK_F_PAIR8; /* two antennas: half of what four take on USB and on the CPU */
    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--channel=", 10)) channel = atoi(argv[i] + 10);
        else if (!strcmp(argv[i], "--session")) session = 1;
        else if (!strcmp(argv[i], "--antennas=4")) format = WALK_F_QUAD8;
        else if (!strcmp(argv[i], "--antennas=1")) format = WALK_F_ONE8;
    }
    const int row = fpvos_ch_row(channel);
    if (row < 0) {
        fprintf(stderr, "join: no channel %d in the list\n", channel);
        return FPVOS_END_RADIO;
    }

    int code = radio_begin((uint32_t)FPVOS_CH[row].mhz * 1000u, WALK_TUNE_QUAD) == 0 ? FPVOS_END_STOPPED : FPVOS_END_RADIO;
    if (code == FPVOS_END_STOPPED && !g_stop) {
        fpvos_osd_link osd;
        const int osd_open = fpvos_osd_link_open(&osd, fpvos_run_root()) == 0;
        walk_pipeline pipe;
        walk_pipeline_init(&pipe, osd_open ? &osd : NULL, 0u, mono_us);
        const walk_sink sink = walk_pipeline_sink(&pipe);
        walk_link link;
        walk_port port;
        walk_feed *feed = NULL;
        uint32_t status = 0u;
        const int linked = walk_link_open(&link, format, 0u, walk_receiver_radio(), &sink) == 0;
        if (linked && s2_bridge_port(&port) == 0) feed = walk_feed_open(&port, &link.track.plan, KEEP, &status);
        if (!feed) {
            fprintf(stderr, "join: no samples from the radio (0x%08x)\n", status);
            code = FPVOS_END_RADIO;
        }
        printf("join: CH %d, %d MHz, receiver: %s\n", channel, FPVOS_CH[row].mhz, walk_receiver_radio()->name);
        if (session) fpvos_session_status("amber", "Listening", "No Walksnail video heard yet", "No signal", -1);
        uint64_t heard = mono_us(), told = heard;
        unsigned most_us = 0u;
        int heard_now = 0;
        while (feed && !g_stop) {
            walk_window *w = walk_feed_next(feed, 20);
            const uint64_t t0 = mono_us();
            if (w) {
                heard = t0;
                const int changed = walk_link_window(&link, w);
                walk_feed_done(feed, w);
                const unsigned us = (unsigned)(mono_us() - t0);
                if (us > most_us) most_us = us;
                if (changed) (void)walk_feed_plan(feed, &link.track.plan);
            } else if (t0 - heard > DEAF_MS * 1000u) {
                code = FPVOS_END_STREAM;
                break;
            }
            if (pipe.failed) {
                code = pipe.video ? FPVOS_END_SETTING : FPVOS_END_SCREEN;
                break;
            }
            const int now = !walk_track_locked(&link.track) ? 0 : pipe.video && pipe.last.linked ? 2 : 1;
            if (session && now != heard_now) {
                heard_now = now;
                if (now == 2) fpvos_session_status("green", "Receiving", "Walksnail video", "Video", -1);
                else if (now == 1) fpvos_session_status("amber", "Signal", "A Walksnail signal, but no picture from it", "No picture", -1);
                else fpvos_session_status("amber", "Listening", "No Walksnail video heard", "No signal", -1);
            }
            if (t0 - told < 1000000u) continue;
            told = t0;
            tell(&link, feed, &pipe, most_us);
            most_us = 0u;
            if (osd_open) {
                const int shown = fpvos_osd_link_tick(&osd, pipe.last.kbps, pipe.last.quality);
                if (pipe.video) fpvos_video_show_ui(pipe.video, shown || session);
                if (pipe.last.armed >= 0) (void)fpvos_osd_link_armed(&osd, pipe.last.armed);
            }
        }
        if (feed) walk_feed_close(feed);
        if (linked) walk_link_close(&link);
        walk_pipeline_close(&pipe);
        if (osd_open) fpvos_osd_link_close(&osd);
    }
    if (fpvos_radio_stock() != 0) return FPVOS_END_RADIO;
    return g_stop ? FPVOS_END_STOPPED : code;
}

static int record_usage(void) {
    fprintf(stderr, "usage: walksnail_view record --channel=N|--khz=N --out=FILE [--seconds=10] [--format=one8|pair8|quad8|one16] [--antenna=N]\n"
                    "                             [--gain=DB] [--bursts]\n");
    return 2;
}

int cmd_record(int argc, char **argv) {
    static const char *const formats[WALK_F_COUNT] = { "quad8", "one16", "pair8", "one8" };
    walk_record_how how = { .format = WALK_F_ONE8, .gain_db = WALK_GAIN_AUTO };
    const char *out = NULL;
    double seconds = 10.0;
    for (int i = 2; i < argc; i++) {
        const char *v = strchr(argv[i], '=');
        v = v ? v + 1 : "";
        if (!strncmp(argv[i], "--channel=", 10) && fpvos_ch_row(atoi(v)) >= 0) how.khz = (uint32_t)FPVOS_CH[fpvos_ch_row(atoi(v))].mhz * 1000u;
        else if (!strncmp(argv[i], "--khz=", 6)) how.khz = (uint32_t)strtoul(v, NULL, 10);
        else if (!strncmp(argv[i], "--out=", 6)) out = v;
        else if (!strncmp(argv[i], "--seconds=", 10)) seconds = atof(v);
        else if (!strncmp(argv[i], "--antenna=", 10)) how.pick = (uint32_t)strtoul(v, NULL, 10);
        else if (!strncmp(argv[i], "--gain=", 7)) how.gain_db = atoi(v);
        else if (!strcmp(argv[i], "--bursts")) how.follow = 1;
        else if (!strncmp(argv[i], "--format=", 9)) {
            for (how.format = 0; how.format < WALK_F_COUNT && strcmp(v, formats[how.format]); how.format++) { }
        } else return record_usage();
    }
    if (how.format == WALK_F_PAIR8) how.pick /= 2u; /* the pair that has this antenna */
    walk_plan p = { .format = how.format, .pick = how.pick, .at = WALK_AT_NOW, .period = WALK_CHUNK, .chunks = 1u };
    if (!out || !*out || !how.khz || !walk_plan_ok(&p) || !(seconds > 0.0 && seconds <= 3600.0) ||
        (how.gain_db != WALK_GAIN_AUTO && (how.gain_db < -41 || how.gain_db > 45))) return record_usage();
    how.windows = (uint32_t)(seconds * WALK_STREAM_HZ / (how.follow ? WALK_PERIOD_256 / 256 : (int)(WALK_CHUNKS_MAX * WALK_CHUNK))) + 1u;
    const size_t each = (size_t)WALK_WINDOW_SAMPLES * walk_sample_bytes(how.format);
    how.keep = (unsigned)((128u << 20) / each); /* 128 MB: what the disk may fall behind */

    FILE *f = fopen(out, "wbx"); /* never over another recording */
    if (!f) {
        fprintf(stderr, "record: %s: %s\n", out, strerror(errno));
        return 1;
    }
    const uint32_t mode = (how.format == WALK_F_ONE16 ? 0u : WALK_TUNE_QUAD) | (how.gain_db == WALK_GAIN_AUTO ? 0u : WALK_TUNE_GAIN(how.gain_db));
    walk_record_result r = { .failed = -1 };
    walk_port port;
    if (radio_begin(how.khz, mode) == 0 && !g_stop && s2_bridge_port(&port) == 0) (void)walk_record(&port, &how, f, stdout, &g_stop, &r);
    if (fclose(f) != 0 && !r.failed) r.failed = errno;
    const int stock = fpvos_radio_stock();
    printf("record: %s: %u windows, %llu bytes; lost %u, dropped %u, cut %u, skipped %u\n", out, r.windows, (unsigned long long)r.bytes, r.feed.lost,
           r.feed.dropped, r.feed.cut, r.feed.skipped);
    if (r.failed) fprintf(stderr, "record: %s (0x%08x)\n", r.failed > 0 ? strerror(r.failed) : "the radio gave no samples, or stopped", r.feed.status);
    if (stock != 0) fprintf(stderr, "record: DJI's radio firmware is not back. Restart the goggles.\n");
    return r.failed || stock ? 1 : 0;
}

int cmd_decode(int argc, char **argv) {
    const char *in = argc > 2 ? argv[2] : "", *out = NULL;
    for (int i = 3; i < argc; i++) if (!strncmp(argv[i], "--out=", 6)) out = argv[i] + 6;
    FILE *f = fopen(in, "rb"), *to = out ? fopen(out, "wbx") : NULL;
    if (!f || (out && !to)) {
        fprintf(stderr, "decode: %s: %s\n", f ? out : in, strerror(errno));
        if (f) fclose(f);
        return 1;
    }
    walk_decode_result r;
    const int st = walk_decode_file(f, to, &r);
    fclose(f);
    if (to && fclose(to) != 0) fprintf(stderr, "decode: %s: %s\n", out, strerror(errno));
    if (st != 0) fprintf(stderr, "decode: %s is not a recording, or ends early\n", in);
    printf("decode: %u windows, %u bursts, %u pictures, %llu bytes; a window took %.0f us, %.0f at most; %u of them longer than the 7163 there are\n", r.windows, r.bursts, r.pictures,
           (unsigned long long)r.bytes, r.mean_us, r.most_us, r.over);
    return st != 0;
}
