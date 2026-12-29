/*
 * service_leak_test.c — injected failures on fpvos_enlarge_open, fpvos_osd_link_open, and
 * fpvos_radio_claim (walksnail lock busy): those paths must release fds, HAL devices, and mutexes.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include "fpvos_enlarge.h"
#include "fpvos_osd_link.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "tg_walksnail_contract.h"

volatile sig_atomic_t g_stop;

/* ---- --wrap=socket / --wrap=pthread_mutex_destroy ---- */
volatile int g_fail_socket;
volatile unsigned g_socket_calls;
volatile unsigned g_mutex_destroy;

int __real_socket(int domain, int type, int protocol);
int __wrap_socket(int domain, int type, int protocol) {
    g_socket_calls++;
    if (g_fail_socket) {
        errno = EMFILE;
        return -1;
    }
    return __real_socket(domain, type, protocol);
}

int __real_pthread_mutex_destroy(pthread_mutex_t *mutex);
int __wrap_pthread_mutex_destroy(pthread_mutex_t *mutex) {
    g_mutex_destroy++;
    return __real_pthread_mutex_destroy(mutex);
}

static int count_fds(void) {
    DIR *d = opendir("/proc/self/fd");
    assert(d);
    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL)
        if (e->d_name[0] != '.') n++;
    closedir(d);
    return n;
}

static void expect_fds(int baseline) {
    const int now = count_fds();
    if (now != baseline) {
        fprintf(stderr, "service_leak_test: fd leak: had %d, now %d\n", baseline, now);
        abort();
    }
}

/* ---- fpvos_enlarge HAL stand-in (like fpvos_enlarge_test.c) ---- */
static uintptr_t g_2d_width = 1920u;
static int g_2d_create_fail;
static unsigned g_2d_close;
static uintptr_t g_2d_dev = (uintptr_t)&g_2d_close;

int duss_hal_2d_device_open(void *cfg, void **dev);
int duss_hal_2d_create_instance(void *dev, const uint8_t *cfg, void **inst);
int duss_hal_2d_device_close(void *dev);
int duss_hal_2d_draw(void *inst, void *param);

int duss_hal_2d_device_open(void *cfg, void **dev) {
    (void)cfg;
    *dev = (void *)g_2d_dev;
    return 0;
}
int duss_hal_2d_create_instance(void *dev, const uint8_t *cfg, void **inst) {
    assert((uintptr_t)dev == g_2d_dev && cfg[0] == 0u && cfg[1] == 1u && cfg[2] == 1u);
    if (g_2d_create_fail) return -1;
    *inst = (void *)g_2d_width;
    return 0;
}
int duss_hal_2d_device_close(void *dev) {
    assert((uintptr_t)dev == g_2d_dev);
    g_2d_close++;
    return 0;
}
int duss_hal_2d_draw(void *inst, void *param) {
    (void)inst;
    (void)param;
    return 0;
}

static void test_enlarge_create_fail(void) {
    void *self = dlopen(NULL, RTLD_NOW);
    assert(self);
    const int base = count_fds();
    g_2d_create_fail = 1;
    g_2d_close = 0;
    fpvos_enlarge e;
    assert(fpvos_enlarge_open(&e, self, 1920) == -1);
    assert(g_2d_close == 1u);
    expect_fds(base);
    g_2d_create_fail = 0;
    assert(fpvos_enlarge_open(&e, self, 1920) == 0);
    fpvos_enlarge_close(&e);
    assert(g_2d_close == 2u);
    expect_fds(base);
    dlclose(self);
}

/* ---- OSD link ---- */
static void test_osd_link_failures(void) {
    char root[] = "/tmp/svc_leak_osd_XXXXXX";
    assert(mkdtemp(root));
    const int base = count_fds();
    fpvos_osd_link l;
    g_fail_socket = 1;
    g_socket_calls = 0;
    g_mutex_destroy = 0;
    assert(fpvos_osd_link_open(&l, root) == -1);
    assert(g_socket_calls == 1u);
    assert(g_mutex_destroy == 1u);
    g_fail_socket = 0;
    expect_fds(base);

    char long_root[sizeof(((struct sockaddr_un *)0)->sun_path) + 64];
    memset(long_root, 'a', sizeof long_root - 1u);
    long_root[sizeof long_root - 1u] = 0;
    g_socket_calls = 0;
    g_mutex_destroy = 0;
    assert(fpvos_osd_link_open(&l, long_root) == -1);
    assert(g_socket_calls == 0u);
    assert(g_mutex_destroy == 1u);
    expect_fds(base);

    assert(fpvos_osd_link_open(&l, root) == 0);
    fpvos_osd_link_close(&l);
    expect_fds(base);
    assert(rmdir(root) == 0);
}

/* ---- session: radio claim error paths ---- */
static char g_sess_root[] = "/tmp/svc_leak_sess_XXXXXX";

const char *fpvos_run_root(void) { return g_sess_root; }

static void test_session_radio_claim_busy(void) {
    char walksnail_dir[512], lock[512];
    assert(snprintf(walksnail_dir, sizeof walksnail_dir, "%s/walksnail", g_sess_root) > 0);
    assert(mkdir(walksnail_dir, 0771) == 0 || errno == EEXIST);
    assert(snprintf(lock, sizeof lock, "%s/%s", walksnail_dir, TG_WALKSNAIL_LOCK_FILE) > 0);
    const int hold = open(lock, O_RDWR | O_CREAT, 0644);
    assert(hold >= 0);
    assert(flock(hold, LOCK_EX | LOCK_NB) == 0);
    const int base = count_fds();
    const char *why = NULL;
    assert(fpvos_radio_claim(&why) == -1);
    assert(why && strcmp(why, "Walksnail already runs") == 0);
    expect_fds(base);
    close(hold);
    unlink(lock);
}

int main(void) {
    signal(SIGALRM, SIG_DFL);
    alarm(120);
    assert(mkdtemp(g_sess_root));
    test_enlarge_create_fail();
    test_osd_link_failures();
    test_session_radio_claim_busy();
    char walksnail_dir[512];
    assert(snprintf(walksnail_dir, sizeof walksnail_dir, "%s/walksnail", g_sess_root) > 0);
    assert(rmdir(walksnail_dir) == 0);
    assert(rmdir(g_sess_root) == 0);
    printf("service_leak_test: ok\n");
    return 0;
}
