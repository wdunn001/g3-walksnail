/*
 * fpvos_channels.h — the channels the list offers, and the file that keeps the last one.
 *
 * PLACEHOLDERS: these are upstream's four frequencies. The Avatar channel frequencies have to come from the protocol
 * specification (the beacon is at channel + 2.5 MHz).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_CHANNELS_H
#define FPVOS_CHANNELS_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tg_walksnail_contract.h"

static const struct { int index, mhz; } FPVOS_CH[] = { { 23, 5740 }, { 24, 5770 }, { 25, 5805 }, { 15, 5839 } };
#define FPVOS_NCH ((int)(sizeof FPVOS_CH / sizeof *FPVOS_CH))

static inline int fpvos_ch_row(int index) {
    for (int i = 0; i < FPVOS_NCH; i++) if (FPVOS_CH[i].index == index) return i;
    return -1;
}

/* The last channel; the default when there is none, or one the list does not have. */
static inline int fpvos_ch_load(const char *data_dir) {
    char path[320], line[64];
    int ch = TG_WALKSNAIL_DEFAULT_CHANNEL;
    snprintf(path, sizeof path, "%s/" TG_WALKSNAIL_CONF_FILE, data_dir);
    FILE *f = fopen(path, "r");
    while (f && fgets(line, sizeof line, f))
        if (!strncmp(line, "channel=", 8) && fpvos_ch_row(atoi(line + 8)) >= 0) ch = atoi(line + 8);
    if (f) fclose(f);
    return ch;
}

/* A file of the run directory with a channel in it: -1 when there is none that the list has */
static inline int fpvos_ch_file(const char *path) {
    char line[16] = "";
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    const int ok = fgets(line, sizeof line, f) && fpvos_ch_row(atoi(line)) >= 0;
    fclose(f);
    return ok ? atoi(line) : -1;
}

#endif /* FPVOS_CHANNELS_H */
