/*
 * channels.c — the channel list: what the menu and the WALKSNAIL row in Select Aircraft open.
 *
 * A channel starts a session on it (walksnail_view session), in place of the one that runs. `channels --last` starts the
 * last channel without the list. There is no scan, no pairing and nothing to set on the air unit: the goggles only listen.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "fpvos_channels.h"
#include "fpvos_session.h"
#include "tg_contract.h"
#include "tg_walksnail_contract.h"
#include "tg_status.h"
#include "tg_ui.h"
#include "tgc.h"

#define STOP_WAIT_S 60
enum { DO_NOTHING = 0, DO_WATCH };

static char g_data[256], g_lock[320], g_leave[320], g_status[320], g_channel[320];

static int runs(void) { return fpvos_lock_held(g_lock); }

/* What Home says too, in one line. A failure stays there until the next session. */
static const char *status_text(int on) {
    static char text[2 * TG_STATUS_TEXT + 8];
    static struct stat last;
    static tg_status s;
    if (tg_status_load(g_status, &last, &s) < 0 || !tg_status_writer_alive(&s)) return on ? "Starting" : "Off";
    if (s.tone != TG_TONE_RED) return s.detail;
    snprintf(text, sizeof text, "%s  ·  %s", s.value, s.detail);
    return text;
}

/* Pick something: DO_*, and the channel in *ch. The status, the readings and "on air" are as in the Analog mod's list. */
static int list(tg_ui *ui, int *ch) {
    const int kept = *ch;
    int sel = 0;
    for (;;) {
        const int on = runs(), there = on ? fpvos_ch_file(g_channel) : -1;
        *ch = there >= 0 ? there : kept;
        if (!sel) sel = 1 + fpvos_ch_row(*ch);
        char label[FPVOS_NCH][32], now[16];
        tg_ui_item it[FPVOS_NCH + 1];
        int n = 0;
        memset(it, 0, sizeof it);
        it[n++] = (tg_ui_item){ .label = "Channel (placeholder frequencies)", .kind = TG_ITEM_HEADER };
        for (int i = 0; i < FPVOS_NCH; i++) {
            snprintf(label[i], sizeof label[i], "CH %d   %d MHz", FPVOS_CH[i].index, FPVOS_CH[i].mhz);
            const int last = FPVOS_CH[i].index == *ch;
            it[n++] = (tg_ui_item){ .label = label[i], .kind = TG_ITEM_ACTION,
                                    .tag = !last ? NULL : on ? "on air" : "last" };
        }
        if (sel >= n) sel = 1;

        snprintf(now, sizeof now, "CH %d", *ch);
        const uint32_t dot = on ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY;
        const tg_ui_tab tab = { .label = "Channels", .icon = TG_ICON_PICTURE, .dot = on ? TG_UI_DOT_GREEN : 0 };
        const tg_ui_line live[2] = { { .label = "Mode", .value = on ? "Walksnail" : "O4", .dot = dot },
                                     { .label = "Channel", .value = now, .dot = dot } };
        const tg_ui_screen s = { .tabs = &tab, .ntabs = 1, .focus = 1,
                                 .head = { .title = "Walksnail channels", .status = status_text(on) },
                                 .live = live, .nlive = 2, .items = it, .n = n, .sel = sel, .hint = "BACK  close" };
        (void)tg_ui_load_palette(ui);
        tg_ui_pane(ui, &s);
        tg_ui_present(ui);
        const int k = tg_ui_key(ui, 1000);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) return DO_NOTHING;
        if (k == TG_UI_UP) sel = tg_ui_move(it, n, sel, -1);
        if (k == TG_UI_DOWN) sel = tg_ui_move(it, n, sel, 1);
        if (k != TG_UI_OK) continue;
        if (sel >= 1 && sel <= FPVOS_NCH) {
            *ch = FPVOS_CH[sel - 1].index;
            return DO_WATCH;
        }
    }
}

/* End the running session: 0 once it has given the radio back. */
static int stop_session(tg_ui *ui) {
    if (!runs()) return 0;
    if (tgc_write_str(g_leave, "1\n") != 0) return -1;
    if (ui) {
        tg_ui_message(ui, "Stopping Walksnail", "The radio goes back to O4");
        tg_ui_present(ui);
    }
    for (int i = 0; i < STOP_WAIT_S * 10; i++) {
        if (!runs()) return 0;
        if (ui) { if (tg_ui_key(ui, 100) == TG_UI_EXIT) return -1; }
        else usleep(100000);
    }
    return -1;
}

int main(int argc, char **argv) {
    const char *data = getenv("TG_DATA_DIR"), *run = getenv("TG_RUN_DIR");
    snprintf(g_data, sizeof g_data, "%s", data && *data ? data : TG_PATH_DATA "/walksnail");
    if (!run || !*run) run = TG_PATH_RUN "/walksnail";
    snprintf(g_lock, sizeof g_lock, "%s/" TG_WALKSNAIL_LOCK_FILE, run);
    snprintf(g_leave, sizeof g_leave, "%s/" TG_WALKSNAIL_LEAVE_FILE, run);
    snprintf(g_status, sizeof g_status, "%s/" TG_HOME_STATUS, run);
    snprintf(g_channel, sizeof g_channel, "%s/" TG_WALKSNAIL_CHANNEL_FILE, run);

    int ch = fpvos_ch_load(g_data), what = DO_WATCH;
    if (argc > 1 && !strcmp(argv[1], "--last")) {
        if (runs()) return 0;
    } else {
        tg_ui *ui = tg_ui_open_popup("walksnail_channels");
        if (!ui) return 1;
        tg_ui_key_sounds(ui);
        what = list(ui, &ch);
        if (what != DO_NOTHING && stop_session(ui) != 0) what = DO_NOTHING;
        tg_ui_close(ui);
        if (what == DO_NOTHING) return 0;
        char path[320], text[32];
        snprintf(path, sizeof path, "%s/" TG_WALKSNAIL_CONF_FILE, g_data);
        snprintf(text, sizeof text, "channel=%d\n", ch);
        if (tgc_write_str(path, text) != 0) return 1;
    }
    execl(TG_PATH_CURRENT "/mods/walksnail/bin/walksnail_view", "walksnail_view", "session", (char *)NULL);
    return 127;
}
