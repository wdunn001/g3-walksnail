/*
 * avatar_init_race_test.c — first calls of avatar_phy_get() and avatar_fft() from several threads at once: their tables are made on first use.
 *
 * Tables are made once in a process, so every round is a child process that has not made them yet. ThreadSanitizer reports two threads that make a table
 * together, or one that reads it before it is whole; in any build every thread must have seen the whole table.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#undef NDEBUG
#include "avatar_fx.h"
#include "avatar_phy.h"

#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

enum { THREADS = 4, ROUNDS = 40, N = 2048, TONE = 37, LEVEL = 1000 };

static pthread_barrier_t g_start;
static avatar_ci16 g_in[N];
static struct { avatar_phy phy; avatar_ci16 out[N]; } g_saw[THREADS];

static void *first(void *arg) {
    const int k = (int)(size_t)arg;
    pthread_barrier_wait(&g_start);
    /* half of them come to the one table first, half to the other */
    if (k & 1) avatar_fft(g_in, g_saw[k].out, N);
    memcpy(&g_saw[k].phy, avatar_phy_get(), sizeof g_saw[k].phy);
    if (!(k & 1)) avatar_fft(g_in, g_saw[k].out, N);
    return NULL;
}

static int child(void) {
    pthread_t t[THREADS];
    assert(!pthread_barrier_init(&g_start, NULL, THREADS));
    for (int k = 0; k < THREADS; k++) assert(!pthread_create(&t[k], NULL, first, (void *)(size_t)k));
    for (int k = 0; k < THREADS; k++) assert(!pthread_join(t[k], NULL));
    pthread_barrier_destroy(&g_start);
    static avatar_ci16 after[N];
    avatar_fft(g_in, after, N);
    for (int k = 0; k < THREADS; k++) {
        assert(!memcmp(&g_saw[k].phy, avatar_phy_get(), sizeof g_saw[k].phy));
        assert(!memcmp(g_saw[k].out, after, sizeof after));
        /* what a tone's transform is, whoever made the tables: 1/256 of the sum (avatar_fx.h), all in its bin; elsewhere rounding */
        for (int n = 0; n < N; n++) assert(hypot(g_saw[k].out[n].i - (n == TONE ? LEVEL * N / 256 : 0), g_saw[k].out[n].q) < 32.0);
        /* 9: the scrambler begins with 15 ones, and is x^15 + x^14 + 1 */
        for (int n = 0; n < 32767; n++) assert(g_saw[k].phy.scramble[n] == (n < 15 ? 1 : (g_saw[k].phy.scramble[n - 14] ^ g_saw[k].phy.scramble[n - 15])));
    }
    return 0;
}

int main(void) {
    alarm(240); /* a hang is a failure */
    for (int n = 0; n < N; n++) {
        const double a = 6.283185307179586477 * TONE * n / N;
        g_in[n] = (avatar_ci16){ (int16_t)lrint(LEVEL * cos(a)), (int16_t)lrint(LEVEL * sin(a)) };
    }
    for (int r = 0; r < ROUNDS; r++) {
        fflush(NULL);
        const pid_t pid = fork();
        assert(pid >= 0);
        if (!pid) {
            alarm(60);
            exit(child()); /* exit(), not _exit(): the sanitizer's report turns into the exit code there */
        }
        int status = 0;
        assert(waitpid(pid, &status, 0) == pid);
        if (!WIFEXITED(status) || WEXITSTATUS(status)) {
            fprintf(stderr, "avatar_init_race_test: round %d failed, status 0x%x\n", r, (unsigned)status);
            return 1;
        }
    }
    printf("avatar_init_race_test: ok (%d first uses by %d threads)\n", ROUNDS, THREADS);
    return 0;
}
