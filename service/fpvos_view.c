/*
 * fpvos_view.c — Goggles 3 host service of the Walksnail Avatar mod (installed as walksnail_view). Receive only.
 *
 * Subcommands:
 *   session      What the menu starts: the receiver until another aircraft is chosen (fpvos_session.c)
 *   join         The receiver process the session starts (walk_join.c)
 *   record       Samples from the radio to a file (docs/walkiq.md)
 *   decode FILE  Such a recording through the receiver, without the radio: how long each burst takes (--out=FILE.h265)
 *   replay FILE  A recorded Annex-B HEVC file on the video plane, without the radio (--fps=N)
 *   stock        Restore DJI's stock O4 radio firmware (resets Sparrow2 + restarts dji_sdrs_agent)
 *   panel-guard  The panel's own timing again (panel_out.c)
 *   osd-test     Made-up OSD in DJI's overlay, without the radio
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_osd_link.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "s2_loader.h"
#include "tg_contract.h"
#include "tg_walksnail_contract.h"
#include "video_out.h"
#include "panel_out.h"
#include "walk_pipeline.h"

volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* The file goes through the file receiver and the pipeline, as the radio's pictures do through theirs */
static int cmd_replay(int argc, char **argv) {
    int fps = 60;
    for (int i = 3; i < argc; i++)
        if (!strncmp(argv[i], "--fps=", 6)) fps = atoi(argv[i] + 6);
    if (argc < 3 || fps < 1) {
        fprintf(stderr, "usage: walksnail_view replay <file.h265> [--fps=60]\n");
        return 2;
    }
    FILE *f = fopen(argv[2], "rb");
    if (!f) {
        fprintf(stderr, "walksnail_view: cannot open %s: %s\n", argv[2], strerror(errno));
        return 1;
    }
    walk_pipeline pipe;
    walk_pipeline_init(&pipe, NULL, (uint32_t)(1000000 / fps), mono_us);
    const walk_sink sink = walk_pipeline_sink(&pipe);
    const walk_receiver_ops *ops = walk_receiver_file();
    void *rx = ops->open(&sink);
    static uint8_t chunk[4096];
    size_t n;
    while (rx && !g_stop && !pipe.failed && (n = fread(chunk, 1, sizeof chunk, f)) > 0) {
        const walk_dsp_result r = { .type = WALK_DSP_HEVC_BYTES, .data = chunk, .len = n };
        (void)ops->push_dsp(rx, &r);
    }
    fclose(f);
    if (rx) {
        ops->flush(rx);
        ops->close(rx);
    }
    uint32_t dec = 0, pushed = 0, skipped = 0, errs = 0;
    if (pipe.video) fpvos_video_stats(pipe.video, &dec, &pushed, &skipped, &errs);
    fprintf(stderr, "walksnail_view: replay done (submitted=%u dropped=%u decoded=%u shown=%u skipped=%u errors=%u)\n",
            pipe.submitted, pipe.dropped, dec, pushed, skipped, errs);
    walk_pipeline_close(&pipe);
    return rx && !pipe.failed && pipe.submitted ? 0 : 1;
}

static uint8_t *load_asset_file(const char *rel_name, size_t max_len, size_t *out_len) {
    char paths[2][384];
    int npaths = 0;

    char exe[320];
    ssize_t elen = readlink("/proc/self/exe", exe, sizeof exe - 1u);
    if (elen > 0) {
        exe[elen] = 0;
        char *slash = strrchr(exe, '/');
        if (slash) {
            *slash = 0; /* .../bin */
            char *parent = strrchr(exe, '/');
            if (parent) {
                *parent = 0; /* mod root */
                snprintf(paths[npaths++], sizeof paths[0], "%s/assets/%s", exe, rel_name);
            }
        }
    }
    snprintf(paths[npaths++], sizeof paths[0], TG_PATH_CURRENT "/mods/walksnail/assets/%s", rel_name);

    for (int i = 0; i < npaths; i++) {
        FILE *f = fopen(paths[i], "rb");
        if (!f) continue;
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz <= 0 || (size_t)sz > max_len) { fclose(f); continue; }
        uint8_t *buf = malloc((size_t)sz);
        if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
            free(buf);
            fclose(f);
            continue;
        }
        fclose(f);
        *out_len = (size_t)sz;
        fprintf(stderr, "walksnail_view: loaded %s (%zu B)\n", paths[i], *out_len);
        return buf;
    }
    fprintf(stderr, "walksnail_view: missing asset %s\n", rel_name);
    return NULL;
}

uint8_t *fpvos_load_ap_image(size_t *out_len) {
    return load_asset_file("walksnail_ap.bin", (size_t)TG_S2DSP_AP_STANDALONE_MAX, out_len);
}

uint8_t *fpvos_load_l1c_image(size_t *out_len) {
    return load_asset_file("walksnail_l1c_standalone.bin", 65536u, out_len);
}

uint8_t *fpvos_load_dsp_image(int which, size_t *out_len) {
    return load_asset_file(which ? "avatar_dsp.bin" : "avatar_dsp_boot.bin", which ? 0x30000u : 4096u, out_len);
}

const char *fpvos_run_root(void) {
    const char *r = getenv("TG_RUN_ROOT");
    return r && *r ? r : TG_PATH_RUN;
}

/* Bench: a made-up OSD in DJI's overlay for a while, without radio or picture. */
static int cmd_osd_test(int argc, char **argv) {
    const int seconds = argc > 2 ? atoi(argv[2]) : 20;
    fpvos_osd_link l;
    if (fpvos_osd_link_open(&l, fpvos_run_root()) != 0) return 1;
    int taken = 0;
    for (int t = 0; t < seconds * 10 && !g_stop; t++) {
        walk_osd_screen s;
        char line[WALK_OSD_COLS + 1];
        memset(&s, 0, sizeof s);
        memset(s.cell[0], '-', sizeof s.cell[0]);
        memset(s.cell[WALK_OSD_ROWS - 1], '-', sizeof s.cell[0]);
        int n = snprintf(line, sizeof line, "WALKSNAIL OSD TEST %d.%d", t / 10, t % 10);
        memcpy(&s.cell[4][15], line, (size_t)n);
        for (int c = 0x20; c < 0x100; c++) s.cell[7 + (c - 0x20) / 32][10 + c % 32] = (uint8_t)c; /* the font */
        fpvos_osd_link_screen(&l, &s);
        if (t % 10 == 0) taken = fpvos_osd_link_tick(&l, 1000 + 100 * (t / 10), 100 - 5 * (t / 10 % 21));
        usleep(100000);
    }
    fpvos_osd_link_close(&l);
    printf("osd-test: %s\n", taken ? "the preload took the screens" : "no preload listening");
    return taken ? 0 : 1;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    const char *cmd = (argc > 1) ? argv[1] : "";

    if (!strcmp(cmd, "session")) return cmd_session(argc, argv);
    if (!strcmp(cmd, "replay")) return cmd_replay(argc, argv);
    if (!strcmp(cmd, "decode")) return cmd_decode(argc, argv);
    if (!strcmp(cmd, "compare")) return cmd_compare(argc, argv);
    if (!strcmp(cmd, "panel-guard")) return panel_out_guard_main(fpvos_video_panel_reset);
    if (!strcmp(cmd, "osd-test")) return cmd_osd_test(argc, argv);

    const int join = !strcmp(cmd, "join"), stock = !strcmp(cmd, "stock"), record = !strcmp(cmd, "record");
    if (join || stock || record) {
        const char *why = NULL;
        const int child = join && argc > 2 && !strcmp(argv[2], "--session"); /* has the session's lock */
        if (child && !fpvos_radio_claimed()) {
            fprintf(stderr, "walksnail_view: --session is for the session to start, which has the radio\n");
            return 1;
        }
        if (!child && fpvos_radio_claim(&why) != 0) {
            fprintf(stderr, "walksnail_view: %s\n", why);
            return 1;
        }
        if (child) fpvos_session_status_on();
        if (record) return cmd_record(argc, argv);
        return join ? cmd_join(argc, argv) : fpvos_radio_stock() == 0 ? 0 : 1;
    }

    fprintf(stderr, "usage: walksnail_view session|join --channel=N|record --channel=N --out=FILE|decode <file>|replay <file>|osd-test|stock\n");
    return 2;
}
