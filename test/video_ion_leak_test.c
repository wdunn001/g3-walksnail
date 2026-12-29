/*
 * video_ion_leak_test.c — make_frame and decoder_run must release ION memory when mem_map fails
 * or returns a null address after mem_alloc succeeds.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "../service/video_out.c"

#undef NDEBUG
#include <assert.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

static unsigned g_alloc, g_map_calls, g_free, g_freed_n;
static void *g_freed[16];
static uintptr_t g_ion_tag;
static int g_map_fail;   /* fail mem_map on this call number (1-based), 0: none */
static int g_map_null;   /* return 0 from mem_map but leave *va NULL */
static int g_device_start_fail;
static unsigned g_decstrm_calls;
static int g_decstrm_fail_at; /* fail decstrm on this call (1-based), 0: never */
static int g_display_open_fail, g_dev_close_n;

static int fake_mem_alloc(void *ion, void **mem, uint32_t size, uint32_t align, uint32_t a5, uint32_t a6) {
    (void)ion;
    (void)size;
    (void)align;
    (void)a5;
    (void)a6;
    g_alloc++;
    *mem = (void *)(uintptr_t)(0x4000u + ++g_ion_tag);
    return 0;
}

static int fake_mem_map(void *mem, void **va) {
    g_map_calls++;
    if (g_map_fail && g_map_calls == (unsigned)g_map_fail) return -1;
    if (g_map_null && g_map_calls == 1u) {
        *va = NULL;
        return 0;
    }
    static char backing[64];
    (void)mem;
    *va = backing;
    return 0;
}

static int fake_mem_free(void *mem) {
    assert(g_freed_n < sizeof g_freed / sizeof g_freed[0]);
    g_freed[g_freed_n++] = mem;
    g_free++;
    return 0;
}

static void reset_ion_hooks(void) {
    memset(&H, 0, sizeof H);
    H.loaded = 1;
    H.mem_alloc = fake_mem_alloc;
    H.mem_map = fake_mem_map;
    H.mem_free = fake_mem_free;
    g_alloc = g_map_calls = g_free = g_freed_n = g_ion_tag = 0;
    g_map_fail = g_map_null = g_device_start_fail = 0;
    g_decstrm_calls = 0;
    g_decstrm_fail_at = 0;
    g_display_open_fail = g_dev_close_n = 0;
}

static void test_make_frame_map_fail(void) {
    reset_ion_hooks();
    g_map_fail = 1;
    fpvos_video_out v = { .ion = (void *)1 };
    void *va = NULL;
    assert(!make_frame(&v, 1280, 720, 1920, 4096u, &va));
    assert(g_alloc == 1u && g_map_calls == 1u && g_free == 1u);
    assert(g_freed[0] == (void *)(uintptr_t)0x4001u);
}

static void test_make_frame_null_va(void) {
    reset_ion_hooks();
    g_map_null = 1;
    fpvos_video_out v = { .ion = (void *)1 };
    void *va = (void *)1;
    assert(!make_frame(&v, 640, 360, 768, 2048u, &va));
    assert(g_alloc == 1u && g_free == 1u);
    assert(va == NULL);
}

static int fake_device_start(void *h, void *cfg) {
    (void)h;
    (void)cfg;
    return g_device_start_fail ? -1 : 0;
}

static int fake_decstrm(void *vdec, void *req) {
    (void)vdec;
    (void)req;
    g_decstrm_calls++;
    if (g_decstrm_fail_at && g_decstrm_calls == (unsigned)g_decstrm_fail_at) return -1;
    return 0;
}

static int fake_device_open(const char *name, void *cfg, void **h) {
    (void)name;
    (void)cfg;
    *h = (void *)0x55u;
    return 0;
}

static int fake_device_close(void *h) {
    if (h) g_dev_close_n++;
    return 0;
}

static int fake_display_open(void *dev, void **disp, uint8_t vop) {
    (void)dev;
    (void)vop;
    if (g_display_open_fail) return -1;
    *disp = (void *)0x56u;
    return 0;
}

static int fake_device_stop(void *h, void *cfg) {
    (void)h;
    (void)cfg;
    return 0;
}

static void test_decoder_run_device_start_fail(void) {
    reset_ion_hooks();
    g_device_start_fail = 1;
    H.device_start = fake_device_start;
    H.decstrm = fake_decstrm;
    fpvos_video_out v = { .ion = (void *)1 };
    void *strm_va[1] = { 0 }, *frame_va[1] = { 0 };
    void *strms[1] = { 0 }, *frames[1] = { 0 };
    vdec_pool_t pool = { .frames = frames, .strms = strms, .nframes = 1, .nstrm = 1 };
    assert(decoder_run(&v, (void *)2, &pool, strm_va, frame_va, 128, 64, 128) == -1);
    assert(g_free == 2u);
    assert(!strms[0] && !frames[0]);
}

static void test_decoder_run_strm_map_fail(void) {
    reset_ion_hooks();
    g_map_fail = 2; /* first strm maps, second fails */
    H.device_start = fake_device_start;
    H.decstrm = fake_decstrm;
    fpvos_video_out v = { .ion = (void *)1 };
    void *strm_va[4] = { 0 }, *frame_va[4] = { 0 };
    void *strms[4] = { 0 }, *frames[4] = { 0 };
    vdec_pool_t pool = { .frames = frames, .strms = strms, .nframes = 1, .nstrm = 2 };
    assert(decoder_run(&v, (void *)2, &pool, strm_va, frame_va, 128, 64, 128) == -1);
    assert(g_free == 2u); /* the second buffer and the first one already in the pool */
    assert(g_freed[0] == (void *)(uintptr_t)0x4002u || g_freed[0] == (void *)(uintptr_t)0x4001u);
    assert(g_freed[1] == (void *)(uintptr_t)0x4001u || g_freed[1] == (void *)(uintptr_t)0x4002u);
    assert(!strms[0] && !strms[1] && !frames[0]);
}

static void test_decoder_run_frame_map_fail(void) {
    reset_ion_hooks();
    g_map_fail = 3; /* one strm map, first frame ok, second frame map fails */
    H.device_start = fake_device_start;
    H.decstrm = fake_decstrm;
    fpvos_video_out v = { .ion = (void *)1 };
    void *strm_va[2] = { 0 }, *frame_va[2] = { 0 };
    void *strms[2] = { 0 }, *frames[2] = { 0 };
    vdec_pool_t pool = { .frames = frames, .strms = strms, .nframes = 2, .nstrm = 1 };
    assert(decoder_run(&v, (void *)2, &pool, strm_va, frame_va, 128, 64, 128) == -1);
    assert(g_free == 3u); /* failed frame desc + pool undo of one strm and one good frame */
    assert(!strms[0] && !frames[0]);
}

static void test_decoder_run_decstrm_fail_second_frame(void) {
    reset_ion_hooks();
    g_decstrm_fail_at = 2;
    H.device_start = fake_device_start;
    H.decstrm = fake_decstrm;
    fpvos_video_out v = { .ion = (void *)1 };
    void *strm_va[2] = { 0 }, *frame_va[2] = { 0 };
    void *strms[2] = { 0 }, *frames[2] = { 0 };
    vdec_pool_t pool = { .frames = frames, .strms = strms, .nframes = 2, .nstrm = 1 };
    assert(decoder_run(&v, (void *)2, &pool, strm_va, frame_va, 128, 64, 128) == -1);
    assert(g_decstrm_calls == 2u);
    assert(g_free == 0u);
    assert(strms[0] && frames[0] && frames[1]);
}

static void test_close_frees_joined_and_ion_without_vdec(void) {
    reset_ion_hooks();
    H.device_stop = fake_device_stop;
    H.device_close = fake_device_close;
    fpvos_video_out *v = calloc(1, sizeof *v);
    assert(v);
    v->hide_fd = -1;
    v->panel.guard = -1;
    v->ion = (void *)0x77u;
    v->strips_n = 2;
    pthread_mutex_init(&v->mu, NULL);
    pthread_cond_init(&v->strm_cv, NULL);
    pthread_cond_init(&v->ret_cv, NULL);
    pthread_cond_init(&v->big_cv, NULL);
    void *va = NULL;
    v->joined[0] = make_frame(v, 640, 360, 768, 2048u, &va);
    v->joined[1] = make_frame(v, 640, 360, 768, 2048u, &va);
    assert(v->joined[0] && v->joined[1]);
    const unsigned ionbufs = 2u;
    fpvos_video_close(v);
    assert(g_free == ionbufs);
    assert(g_dev_close_n == 1);
}

static void test_panel_reset_closes_dev_when_display_open_fails(void) {
    reset_ion_hooks();
    H.device_open = fake_device_open;
    H.display_open = fake_display_open;
    H.device_close = fake_device_close;
    g_display_open_fail = 1;
    assert(fpvos_video_panel_reset() == 1);
    assert(g_dev_close_n == 1);
}

int main(void) {
    signal(SIGALRM, SIG_DFL);
    alarm(120);
    test_make_frame_map_fail();
    test_make_frame_null_va();
    test_decoder_run_device_start_fail();
    test_decoder_run_strm_map_fail();
    test_decoder_run_frame_map_fail();
    test_decoder_run_decstrm_fail_second_frame();
    test_close_frees_joined_and_ion_without_vdec();
    test_panel_reset_closes_dev_when_display_open_fails();
    printf("video_ion_leak_test: ok\n");
    return 0;
}