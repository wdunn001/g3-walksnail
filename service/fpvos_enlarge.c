/*
 * fpvos_enlarge.c — see fpvos_enlarge.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "fpvos_enlarge.h"

#include <dlfcn.h>
#include <stddef.h>
#include <string.h>
#include <time.h>

typedef struct { uint32_t x, y, w, h; } c2d_rect;
typedef struct {
    uint32_t cap;       /* 0: the whole picture, scaled to the output window */
    c2d_rect crop;
    uint32_t more[7];
    void    *frame;
} c2d_plane;
typedef struct {
    uint32_t  blending; /* 0: one plane */
    uint8_t   software, enable[2], pad;
    c2d_plane plane[2];
    uint32_t  cap;
    c2d_rect  window;
    uint32_t  format, rotate, more[9];
    uint32_t  one, pad2;
    void     *out;
    uint32_t  result, pad3;
    uint64_t  pad4;
} c2d_param;
#define C2D_OUT_WINDOW 2u
#define C2D_PLANE_CROP 4u /* a plane's: only its crop rectangle */
#define C2D_NV12       2u

_Static_assert(sizeof(void *) != 8 || (sizeof(c2d_param) == 0xd8 && offsetof(c2d_param, plane[0].frame) == 0x38 &&
               offsetof(c2d_param, plane[1].frame) == 0x70 && offsetof(c2d_param, cap) == 0x78 && offsetof(c2d_param, window) == 0x7c &&
               offsetof(c2d_param, format) == 0x8c && offsetof(c2d_param, one) == 0xb8 && offsetof(c2d_param, out) == 0xc0 &&
               offsetof(c2d_param, result) == 0xc8), "as duss_hal_2d_draw() reads it");

static uint64_t mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

void fpvos_enlarge_close(fpvos_enlarge *e) {
    if (!e) return;
    if (e->inst && e->destroy) (void)e->destroy(e->inst);
    if (e->device && e->device_close) (void)e->device_close(e->device);
    e->draw = NULL;
    e->destroy = NULL;
    e->device_close = NULL;
    e->device = NULL;
    e->inst = NULL;
}

int fpvos_enlarge_open(fpvos_enlarge *e, void *hal, int width) {
    memset(e, 0, sizeof *e);
    e->width = (uint32_t)width;
    int (*device_open)(void *, void **) = NULL;
    int (*create)(void *, const uint8_t *, void **) = NULL;
    void *p = dlsym(hal, "duss_hal_2d_draw");
    memcpy(&e->draw, &p, sizeof p);
    p = dlsym(hal, "duss_hal_2d_device_open");
    memcpy(&device_open, &p, sizeof p);
    /* Both as dji-goggles-3-dangy-ofdm view/c2d.c calls them. Not tried on goggles by us; where one is missing, it is left out */
    p = dlsym(hal, "duss_hal_2d_destroy_instance");
    memcpy(&e->destroy, &p, sizeof p);
    p = dlsym(hal, "duss_hal_2d_device_close");
    memcpy(&e->device_close, &p, sizeof p);
    p = dlsym(hal, "duss_hal_2d_create_instance");
    memcpy(&create, &p, sizeof p);
    static uint64_t zero;
    static const uint8_t config[4] = { 0u, 1u, 1u }; /* the first: draw returns when it is done */
    if (!e->draw || !device_open || !create) return -1;
    if (device_open(&zero, &e->device) != 0) {
        e->device = NULL; /* whatever it wrote there is not an open device */
        return -1;
    }
    if (create(e->device, config, &e->inst) != 0) {
        e->inst = NULL;
        fpvos_enlarge_close(e);
        return -1;
    }
    return 0;
}

int fpvos_enlarge_rows(fpvos_enlarge *e, void *to, void *from, int w, int from_y, int rows, int to_y) {
    c2d_param p;
    memset(&p, 0, sizeof p);
    p.enable[0] = 1u;
    p.plane[0].cap = C2D_PLANE_CROP;
    p.plane[0].crop = (c2d_rect){ 0u, (uint32_t)from_y, (uint32_t)w, (uint32_t)rows };
    p.plane[0].frame = from;
    p.cap = C2D_OUT_WINDOW;
    p.window = (c2d_rect){ 0u, (uint32_t)to_y, (uint32_t)w, (uint32_t)rows };
    p.format = C2D_NV12;
    p.one = 1u;
    p.out = to;
    const int r = e->draw(e->inst, &p);
    return r ? r : (int)p.result;
}

int fpvos_enlarge_picture(fpvos_enlarge *e, void *to, void *from) {
    const uint64_t t0 = mono_us();
    c2d_param p;
    memset(&p, 0, sizeof p);
    p.enable[0] = 1u;
    p.plane[0].frame = from;
    p.cap = C2D_OUT_WINDOW;
    p.window = (c2d_rect){ 0u, 0u, e->width, FPVOS_ENLARGE_TO_H };
    p.format = C2D_NV12;
    p.one = 1u;
    p.out = to;
    const int r = e->draw(e->inst, &p);
    if (r || p.result) return r ? r : (int)p.result;
    const uint32_t us = (uint32_t)(mono_us() - t0);
    e->n++;
    e->us_sum += us;
    if (us > e->us_worst) e->us_worst = us;
    return 0;
}
