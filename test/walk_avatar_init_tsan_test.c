#define _GNU_SOURCE
/*
 * walk_avatar_init_tsan_test.c — concurrent first calls to avatar_phy_get() and avatar_fft().
 *
 * pthread_once guards in service/avatar_phy.c and service/avatar_fft.c fix latent init races if two threads
 * enter before either completes. This process does not call those functions before the worker threads.
 * Under -fsanitize=thread, a broken once implementation should be reported; without TSan this is still a
 * smoke test that both paths run together.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_fx.h"
#include "avatar_phy.h"

#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

static pthread_barrier_t g_bar;

static void *phy_worker(void *arg) {
    (void)arg;
    pthread_barrier_wait(&g_bar);
    const avatar_phy *p = avatar_phy_get();
    assert(p);
    return NULL;
}

static void *fft_worker(void *arg) {
    (void)arg;
    pthread_barrier_wait(&g_bar);
    static avatar_ci16 in[2048], out[2048];
    memset(in, 0, sizeof in);
    avatar_fft(in, out, 2048);
    return NULL;
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    pthread_barrier_init(&g_bar, NULL, 4);
    pthread_t a, b, c, d;
    assert(!pthread_create(&a, NULL, phy_worker, NULL));
    assert(!pthread_create(&b, NULL, phy_worker, NULL));
    assert(!pthread_create(&c, NULL, fft_worker, NULL));
    assert(!pthread_create(&d, NULL, fft_worker, NULL));
    pthread_join(a, NULL);
    pthread_join(b, NULL);
    pthread_join(c, NULL);
    pthread_join(d, NULL);
    pthread_barrier_destroy(&g_bar);
#if defined(__SANITIZE_THREAD__)
    printf("walk_avatar_init_tsan_test: OK (concurrent first init; no TSan race reported)\n");
#elif defined(__clang__) && defined(__has_feature)
# if __has_feature(thread_sanitizer)
    printf("walk_avatar_init_tsan_test: OK (concurrent first init; no TSan race reported)\n");
# else
    printf("walk_avatar_init_tsan_test: OK (concurrent first init; TSan not used)\n");
# endif
#else
    printf("walk_avatar_init_tsan_test: OK (concurrent first init; TSan not used)\n");
#endif
    return 0;
}