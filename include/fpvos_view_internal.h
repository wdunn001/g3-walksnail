/*
 * fpvos_view_internal.h — helpers shared between fpvos_view.c and its sub-command files.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_VIEW_INTERNAL_H
#define FPVOS_VIEW_INTERNAL_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>

extern volatile sig_atomic_t g_stop;

/* Our M7 firmware images, malloc'd; NULL on failure. */
uint8_t *fpvos_load_ap_image(size_t *out_len);
uint8_t *fpvos_load_l1c_image(size_t *out_len);
uint8_t *fpvos_load_dsp_image(int which, size_t *out_len); /* 0: the boot program, 1: the image */

int cmd_join(int argc, char **argv);      /* service/walk_join.c */
int cmd_record(int argc, char **argv);    /* the same */
int cmd_decode(int argc, char **argv);
int cmd_compare(int argc, char **argv);
const char *fpvos_run_root(void);         /* tinkerglass's run directory */

#endif
