/*
 * video_close_test.c — fpvos_video_close() while a helper thread does not come back: the 2D engine that it may still be using
 * stays open. When all helpers have ended, the engine is given back.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "../service/video_out.c" /* first: it asks the system headers for what it needs */

#undef NDEBUG
#include <assert.h>

static int g_destroys, g_closes, g_marker;
static int fake_destroy(void *inst) { assert(inst == &g_marker); g_destroys++; return 0; }
static int fake_close(void *dev) { assert(dev == &g_marker); g_closes++; return 0; }

/* As far as closing looks at it: no display, no return thread, and a decoder was opened, so `v` stays */
static fpvos_video_out *opened(int helpers) {
    fpvos_video_out *v = calloc(1, sizeof *v);
    assert(v);
    v->hide_fd = -1;
    v->panel.guard = -1;
    v->vdec = &g_marker;
    v->helpers = helpers;
    pthread_mutex_init(&v->mu, NULL);
    pthread_cond_init(&v->strm_cv, NULL);
    pthread_cond_init(&v->ret_cv, NULL);
    pthread_cond_init(&v->big_cv, NULL);
    v->enlarge.destroy = fake_destroy;
    v->enlarge.device_close = fake_close;
    v->enlarge.inst = &g_marker;
    v->enlarge.device = &g_marker;
    return v;
}

#include <signal.h>

int main(void) {
    signal(SIGALRM, SIG_DFL);
    alarm(120);
    fpvos_video_out *hung = opened(1); /* one helper that never counts itself off: close waits 3 s for it */
    fpvos_video_close(hung);
    assert(!g_destroys && !g_closes);
    assert(hung->enlarge.inst == &g_marker && hung->enlarge.device == &g_marker);
    free(hung);
    fpvos_video_out *ended = opened(0);
    fpvos_video_close(ended);
    assert(g_destroys == 1 && g_closes == 1);
    free(ended);
    printf("video_close_test: ok\n");
    return 0;
}
