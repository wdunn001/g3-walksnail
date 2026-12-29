/*
 * fpvos_enlarge_test.c — the call to the 2D engine (a stand-in for DJI's library) and its errors.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include <assert.h>
#include <dlfcn.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "fpvos_enlarge.h"

static uint32_t g_width = 1920u;
static int g_open = 0, g_draws, g_fail_at, g_result_at, g_closes, g_destroys;
static int g_frame_from, g_frame_to;
static uint32_t g_crop[4], g_to[4]; /* rows, not a whole picture: from here to there. g_crop[3] 0: whole */

int duss_hal_2d_device_open(void *cfg, void **dev);
int duss_hal_2d_device_close(void *dev);
int duss_hal_2d_create_instance(void *dev, const uint8_t *cfg, void **inst);
int duss_hal_2d_destroy_instance(void *inst);
int duss_hal_2d_draw(void *inst, void *param);

int duss_hal_2d_device_open(void *cfg, void **dev) { assert(cfg); *dev = &g_open; return g_open; }
int duss_hal_2d_device_close(void *dev) { assert(dev == &g_open && g_destroys == g_closes + 1); g_closes++; return 0; } /* its instance first */
int duss_hal_2d_destroy_instance(void *inst) { assert(inst == &g_draws); g_destroys++; return 0; }
int duss_hal_2d_create_instance(void *dev, const uint8_t *cfg, void **inst) {
    assert(dev == &g_open && cfg[0] == 0u && cfg[1] == 1u && cfg[2] == 1u);
    *inst = &g_draws;
    return 0;
}
int duss_hal_2d_draw(void *inst, void *param) {
    assert(inst == &g_draws);
    uint32_t w[0xd8 / 4], out[4] = { 0u, 0u, g_width, 1080u };
    memcpy(w, param, sizeof w);
    assert(w[0] == 0u && ((uint8_t *)param)[4] == 0u && ((uint8_t *)param)[5] == 1u && ((uint8_t *)param)[6] == 0u);
    assert(*(void **)((uint8_t *)param + 0x38) == &g_frame_from && *(void **)((uint8_t *)param + 0xc0) == &g_frame_to);
    if (g_crop[3]) memcpy(out, g_to, sizeof out);
    assert(w[0x08 / 4] == (g_crop[3] ? 4u : 0u) && !memcmp(w + 0x0c / 4, g_crop, sizeof g_crop));
    assert(w[0x78 / 4] == 2u && !memcmp(w + 0x7c / 4, out, sizeof out) && w[0x8c / 4] == 2u && w[0xb8 / 4] == 1u);
    g_draws++;
    if (g_draws == g_result_at) ((uint32_t *)param)[0xc8 / 4] = 7u;
    return g_draws == g_fail_at ? -5 : 0;
}

int main(void) {
    signal(SIGALRM, SIG_DFL);
    alarm(120);
    void *self = dlopen(NULL, RTLD_NOW);
    fpvos_enlarge e;
    assert(fpvos_enlarge_width(1280, 720) == 1920 && fpvos_enlarge_width(1536, 864) == 1920 && fpvos_enlarge_width(960, 720) == 1440 && fpvos_enlarge_width(1152, 864) == 1440);
    assert(!fpvos_enlarge_width(1920, 1080) && !fpvos_enlarge_width(1856, 1044) && !fpvos_enlarge_width(1408, 1056) && !fpvos_enlarge_width(1000, 720));
    g_width = 1440u;
    assert(fpvos_enlarge_open(&e, self, 1440) == 0 && fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 0);
    fpvos_enlarge_close(&e);
    assert(g_closes == 1);
    g_width = 1920u, g_draws = 0;
    assert(fpvos_enlarge_open(&e, self, 1920) == 0);
    assert(fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 0 && fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 0);
    assert(e.n == 2u && g_draws == 2 && e.us_worst <= e.us_sum);
    g_fail_at = 3; /* the call fails */
    assert(fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == -5 && e.n == 2u);
    g_result_at = 4; /* it works, but the kernel reports an error */
    assert(fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 7 && e.n == 2u);
    memcpy(g_crop, (uint32_t[]){ 0u, 16u, 1920u, 540u }, sizeof g_crop);
    memcpy(g_to, (uint32_t[]){ 0u, 540u, 1920u, 540u }, sizeof g_to);
    g_draws = 0, g_fail_at = 2, g_result_at = 3;
    assert(fpvos_enlarge_rows(&e, &g_frame_to, &g_frame_from, 1920, 16, 540, 540) == 0);
    assert(fpvos_enlarge_rows(&e, &g_frame_to, &g_frame_from, 1920, 16, 540, 540) == -5);
    assert(fpvos_enlarge_rows(&e, &g_frame_to, &g_frame_from, 1920, 16, 540, 540) == 7 && e.n == 2u);
    fpvos_enlarge_close(&e);
    assert(g_closes == 2);
    g_open = -1;
    assert(fpvos_enlarge_open(&e, self, 1920) == -1);
    fpvos_enlarge_close(&e); /* the handle that the failed call wrote is not given back */
    assert(g_closes == 2);
    printf("fpvos_enlarge_test: ok\n");
    return 0;
}
