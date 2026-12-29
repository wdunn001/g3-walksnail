/*
 * walk_thread_tsan_test.c — walk_feed's reader thread vs link consumer, stats polling, and Avatar IQ decode.
 *
 * Built with -fsanitize=thread when available; a clean TSan build means ThreadSanitizer reported no races.
 * Without TSan, the same concurrent pattern runs for WALK_TSAN_MS as a stress test, then asserts minimum progress.
 * Under TSan the feed consumer only walks walk_feed_next/done (and stats polling): walk_link_window and parallel
 * walk_receiver_radio() IQ are too heavy to keep up with the radio sim and would drop windows before liveness checks.
 * Those paths run in the non-TSan stress loop below. pthread_once init races are in walk_avatar_init_tsan_test.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_radio_sim.h"

#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#include "avatar_phy.h"
#include "avatar_sim.h"
#include "walk_feed.h"
#include "walk_link.h"
#include "walk_receiver.h"

enum { PERIOD = 160452, BURST = 119296, FIRST = 30000, DEEP = 256, WANT = 24u, FEED_KEEP = 100u };

#if defined(__SANITIZE_THREAD__)
# define WALK_TSAN_LITE 1
#elif defined(__clang__) && defined(__has_feature)
# if __has_feature(thread_sanitizer)
#  define WALK_TSAN_LITE 1
# else
#  define WALK_TSAN_LITE 0
# endif
#else
# define WALK_TSAN_LITE 0
#endif

#if WALK_TSAN_LITE
# define WALK_TSAN_AVATAR_USLEEP 0u
#else
# define WALK_TSAN_AVATAR_USLEEP 500u
#endif

static int8_t *g_vec;
static uint8_t g_video[1u << 16];
static size_t g_video_n;
static int g_format;
static volatile uint64_t g_begin;
static volatile int g_go;

static uint8_t byte_of(uint64_t sample, unsigned k) {
    uint64_t z = (sample % WALK_STREAM_WRAP * 8u + k) * 0x9e3779b97f4a7c15ull;
    z = (z ^ z >> 29) * 0xbf58476d1ce4e5b9ull;
    return (uint8_t)(z >> 40);
}

static void video_load(void) {
    FILE *f = fopen("test/data/testsrc-720p.h265", "rb");
    assert(f);
    g_video_n = fread(g_video, 1, sizeof g_video, f);
    fclose(f);
    assert(g_video_n > 0);
}

static void video_take(uint8_t *to, size_t n, size_t *at) {
    size_t done = 0;
    while (done < n) {
        const size_t left = g_video_n - *at;
        const size_t take = n - done < left ? n - done : left;
        memcpy(to + done, g_video + *at, take);
        done += take;
        *at += take;
        if (*at == g_video_n) *at = 0;
    }
}

static void burst_make(int8_t *vec, uint64_t seed) {
    static cpx *out[2];
    static avatar_ci16 *x[4];
    for (int q = 0; q < 2; q++) if (!out[q]) out[q] = calloc(AVATAR_BURST, sizeof **out);
    for (int a = 0; a < 4; a++) if (!x[a]) x[a] = calloc(PERIOD, sizeof **x);
    for (int q = 0; q < 2; q++) assert(out[q]);
    for (int a = 0; a < 4; a++) assert(x[a]);

    sim_rng rng = { seed, 0, 0 };
    sim_burst b = { 0 };
    b.mod = AVATAR_QPSK;
    b.ports = 1;
    const size_t room = (size_t)avatar_mod_words(b.mod) * 140u;
    size_t at = 0;
    uint8_t seq = 40;
    for (int k = 0; k < AVATAR_BLOCKS; k++, seq++) {
        uint8_t pay[AVATAR_BLOCK_BYTES_MAX] = { 0 };
        video_take(pay, room, &at);
        for (size_t p = 0; p < room / 280u; p++) {
            const uint8_t head[8] = { seq, (uint8_t)(room >> 8), (uint8_t)room, 0, 0, 0, 0, 0x5a };
            memcpy(b.data[k] + 288u * p, head, 8);
            memcpy(b.data[k] + 288u * p + 8u, pay + 280u * p, 280u);
        }
    }
    sim_send(&b, &rng, out);
    sim_path way;
    sim_path_plain(&way, 8.0);
    way.at = FIRST;
    way.carrier_hz = 1200;
    way.ppm = 3;
    sim_receive(&way, 1, out, &rng, 4, x, PERIOD);
    for (int i = 0; i < BURST; i++) {
        vec[2 * i] = (int8_t)(x[0][FIRST + i].i >> 4);
        vec[2 * i + 1] = (int8_t)(x[0][FIRST + i].q >> 4);
    }
}

static void air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
    if (g_go == 1) g_begin = sample + 450000u, g_go = 2;
    for (uint32_t i = 0; i < n; i++) {
        const uint64_t s = sample + i;
        const uint64_t at = g_go && s >= g_begin ? (s - g_begin) % PERIOD : PERIOD;
        for (unsigned a = 0; a < 4u; a++)
            for (unsigned c = 0; c < 2u; c++) out[i][2u * a + c] = byte_of(s + i, 2u * a + c);
        if (at < BURST) {
            const int8_t *v = g_vec + 2 * at;
            for (unsigned a = 0; a < 4u; a++)
                for (unsigned c = 0; c < 2u; c++) out[i][2u * a + c] = (uint8_t)v[c];
        }
        if (g_format == WALK_F_ONE16) {
            int16_t w[4];
            for (unsigned k = 0; k < 4u; k++) w[k] = (int16_t)((int8_t)out[i][k] * 16);
            memcpy(out[i], w, 8);
        }
    }
}

static struct {
    pthread_mutex_t lock;
    pthread_cond_t moved;
    struct { uint8_t data[32768]; size_t n; } q[DEEP];
    unsigned first, n;
    int over;
    pthread_t thread;
} g_bus = { .lock = PTHREAD_MUTEX_INITIALIZER, .moved = PTHREAD_COND_INITIALIZER };

static void host(const uint8_t *data, size_t n) {
    pthread_mutex_lock(&g_bus.lock);
    while (g_bus.n == DEEP && !g_bus.over) pthread_cond_wait(&g_bus.moved, &g_bus.lock);
    if (!g_bus.over) {
        const unsigned i = (g_bus.first + g_bus.n++) % DEEP;
        memcpy(g_bus.q[i].data, data, n);
        g_bus.q[i].n = n;
    }
    if (g_bus.over) g_sim.end = 0;
    pthread_cond_broadcast(&g_bus.moved);
    pthread_mutex_unlock(&g_bus.lock);
}

static uint8_t g_word[256];
static uint32_t g_word_len;

static void ears(void) {
    pthread_mutex_lock(&g_bus.lock);
    if (g_word_len && !g_sim.out_len) {
        sim_send_out(g_word, g_word_len);
        const uint32_t *w = (const uint32_t *)(const void *)g_word;
        if (w[2] == WALK_OP_START) g_go = 1;
        g_word_len = 0;
        pthread_cond_broadcast(&g_bus.moved);
    }
    if (g_bus.over) g_sim.end = 0;
    pthread_mutex_unlock(&g_bus.lock);
    g_sim.wake_at = g_sim.now + 200u;
    g_sim.wake = ears;
}

static void *radio(void *arg) {
    (void)arg;
    ears();
    sim_run(1ull << 40);
    return NULL;
}

static int port_read(void *ctx, const uint8_t **data, int ms) {
    (void)ctx;
    static uint8_t now[32768];
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_nsec += ms * 1000000L;
    t.tv_sec += t.tv_nsec / 1000000000L;
    t.tv_nsec %= 1000000000L;
    int got = 0;
    pthread_mutex_lock(&g_bus.lock);
    while (!g_bus.n && !pthread_cond_timedwait(&g_bus.moved, &g_bus.lock, &t)) { }
    if (g_bus.n) {
        got = (int)g_bus.q[g_bus.first].n;
        memcpy(now, g_bus.q[g_bus.first].data, (size_t)got);
        g_bus.first = (g_bus.first + 1u) % DEEP;
        g_bus.n--;
        pthread_cond_broadcast(&g_bus.moved);
    }
    pthread_mutex_unlock(&g_bus.lock);
    *data = now;
    return got;
}

static int port_write(void *ctx, const void *data, size_t n) {
    (void)ctx;
    pthread_mutex_lock(&g_bus.lock);
    while (g_word_len) pthread_cond_wait(&g_bus.moved, &g_bus.lock);
    memcpy(g_word, data, n);
    g_word_len = (uint32_t)n;
    pthread_mutex_unlock(&g_bus.lock);
    return 0;
}

static void port_close(void *ctx) {
    (void)ctx;
    pthread_mutex_lock(&g_bus.lock);
    g_bus.over = 1;
    pthread_cond_broadcast(&g_bus.moved);
    pthread_mutex_unlock(&g_bus.lock);
    pthread_join(g_bus.thread, NULL);
}

static walk_feed *g_feed;
static walk_link g_link;
static _Atomic unsigned g_threads_stop;
static _Atomic unsigned g_link_windows;
#if !WALK_TSAN_LITE
static _Atomic unsigned g_avatar_units;

static void on_au(void *ctx, const uint8_t *au, size_t len, int keyframe) {
    (void)ctx;
    (void)au;
    (void)len;
    (void)keyframe;
    atomic_fetch_add_explicit(&g_avatar_units, 1u, memory_order_relaxed);
}
#endif

/* Consumer like join/record: track windows while the feed reader runs (no per-window Avatar decode: that would starve USB). */
static void *receiver_loop(void *arg) {
    (void)arg;
    while (!atomic_load_explicit(&g_threads_stop, memory_order_acquire)) {
        walk_window *w = walk_feed_next(g_feed, 20);
        if (w) {
#if WALK_TSAN_LITE
            atomic_fetch_add_explicit(&g_link_windows, 1u, memory_order_relaxed);
            walk_feed_done(g_feed, w);
#else
            const int changed = walk_link_window(&g_link, w);
            atomic_fetch_add_explicit(&g_link_windows, 1u, memory_order_relaxed);
            walk_feed_done(g_feed, w);
            if (changed) (void)walk_feed_plan(g_feed, &g_link.track.plan);
#endif
            sched_yield();
        }
    }
    return NULL;
}

#if !WALK_TSAN_LITE
/* Avatar receiver on its own thread while feed threads run (same ops as join, concurrent with walk_feed). */
static void *avatar_decode_loop(void *arg) {
    (void)arg;
    const walk_sink sink = { NULL, on_au, NULL, NULL };
    const walk_receiver_ops *ops = walk_receiver_radio();
    void *rx = ops->open(&sink);
    assert(rx);
    uint64_t sample = 4294967296ull * 35 / 192 - 3ull * (uint64_t)PERIOD;
    enum { CHUNK = 4096u };
    int16_t *iqbuf = malloc((size_t)CHUNK * 2u * sizeof *iqbuf);
    assert(iqbuf);
    while (!atomic_load_explicit(&g_threads_stop, memory_order_acquire)) {
        for (unsigned i = 0; i < CHUNK; i++) {
            const uint64_t at = (sample + i) % (uint64_t)PERIOD;
            if (at < (uint64_t)BURST) {
                iqbuf[2 * i] = (int16_t)((int8_t)g_vec[2 * (size_t)at] * 16);
                iqbuf[2 * i + 1] = (int16_t)((int8_t)g_vec[2 * (size_t)at + 1] * 16);
            } else {
                iqbuf[2 * i] = iqbuf[2 * i + 1] = 0;
            }
        }
        const walk_iq iq = {
            .iq = iqbuf,
            .samples = CHUNK,
            .rate_hz = AVATAR_RATE_HZ,
            .tick = (uint32_t)(sample * 192ull / 35ull),
            .seq = 0u,
            .antenna = 0u,
        };
        assert(!ops->push_iq(rx, &iq));
        sample += CHUNK;
        if (WALK_TSAN_AVATAR_USLEEP) usleep(WALK_TSAN_AVATAR_USLEEP);
    }
    ops->flush(rx);
    ops->close(rx);
    free(iqbuf);
    return NULL;
}
#endif

static void *stats_loop(void *arg) {
    (void)arg;
    walk_feed_stats last = { 0 };
    while (!atomic_load_explicit(&g_threads_stop, memory_order_acquire)) {
        walk_feed_stats s;
        walk_feed_stats_get(g_feed, &s);
        if (s.windows >= last.windows) last = s;
        usleep(250);
    }
    return NULL;
}

static void bus_reset(void) {
    g_bus.first = 0u;
    g_bus.n = 0u;
    g_bus.over = 0;
    g_word_len = 0u;
    g_go = 0;
}

static void run_once(unsigned ms) {
    g_format = WALK_F_ONE8;
    g_begin = 0;
    bus_reset();

    sim_init(1ull * WALK_STREAM_WRAP - 200000u, 999u, air, host);
    assert(!pthread_create(&g_bus.thread, NULL, radio, NULL));

    const walk_port port = { NULL, port_read, port_write, port_close };
    uint32_t status = 0u;
    assert(!walk_link_open(&g_link, (uint32_t)WALK_F_ONE8, 1u, NULL, NULL));
    g_link.follow = 1;
    const walk_plan plan = g_link.track.plan;
    g_feed = walk_feed_open(&port, &plan, FEED_KEEP, &status);
    assert(g_feed && !status);

    atomic_store_explicit(&g_threads_stop, 0u, memory_order_release);
    atomic_store_explicit(&g_link_windows, 0u, memory_order_release);
#if !WALK_TSAN_LITE
    atomic_store_explicit(&g_avatar_units, 0u, memory_order_release);
#endif

    pthread_t recv, stats;
    assert(pthread_create(&recv, NULL, receiver_loop, NULL) == 0);
    assert(pthread_create(&stats, NULL, stats_loop, NULL) == 0);
#if !WALK_TSAN_LITE
    pthread_t avatar;
    pthread_attr_t big_stack;
    assert(!pthread_attr_init(&big_stack));
    assert(!pthread_attr_setstacksize(&big_stack, 16u * 1024u * 1024u));
    assert(pthread_create(&avatar, &big_stack, avatar_decode_loop, NULL) == 0);
    pthread_attr_destroy(&big_stack);
#endif /* !WALK_TSAN_LITE */

    const uint64_t end = (uint64_t)ms * 1000u;
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (;;) {
        usleep(50000);
        struct timespec t1;
        clock_gettime(CLOCK_MONOTONIC, &t1);
        const uint64_t us = (uint64_t)(t1.tv_sec - t0.tv_sec) * 1000000u + (uint64_t)(t1.tv_nsec - t0.tv_nsec) / 1000u;
        if (us >= end) break;
    }

    atomic_store_explicit(&g_threads_stop, 1u, memory_order_release);
    pthread_join(recv, NULL);
    pthread_join(stats, NULL);
#if !WALK_TSAN_LITE
    pthread_join(avatar, NULL);
#endif

    walk_feed_stats fin;
    walk_feed_stats_get(g_feed, &fin);
    walk_feed_close(g_feed);
    g_feed = NULL;
    walk_link_close(&g_link);

    assert(fin.windows >= WANT / 2u);
    assert(atomic_load_explicit(&g_link_windows, memory_order_acquire) >= WANT / 2u);
    assert(fin.dropped <= fin.windows / 4u);
#if !WALK_TSAN_LITE
    assert(atomic_load_explicit(&g_avatar_units, memory_order_acquire) >= 1u);
#endif
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    (void)avatar_phy_get();
    video_load();

#if defined(__SANITIZE_THREAD__)
    const unsigned ms_default = 30000u;
#elif defined(__clang__) && defined(__has_feature)
# if __has_feature(thread_sanitizer)
    const unsigned ms_default = 30000u;
# else
    const unsigned ms_default = 4000u;
# endif
#else
    const unsigned ms_default = 4000u;
#endif
    const unsigned ms = getenv("WALK_TSAN_MS") ? (unsigned)atoi(getenv("WALK_TSAN_MS")) : ms_default;
    const unsigned stress = getenv("WALK_TSAN_STRESS") ? (unsigned)atoi(getenv("WALK_TSAN_STRESS")) : 1u;
    for (unsigned r = 0; r < stress; r++) {
        g_vec = malloc((size_t)(2 * BURST));
        assert(g_vec);
        burst_make(g_vec, 100u + r);
        run_once(ms);
        free(g_vec);
        g_vec = NULL;
    }

#if defined(__SANITIZE_THREAD__)
    printf("walk_thread_tsan_test: OK (threads exercised; no TSan race reported)\n");
#elif defined(__clang__) && defined(__has_feature)
# if __has_feature(thread_sanitizer)
    printf("walk_thread_tsan_test: OK (threads exercised; no TSan race reported)\n");
# else
    printf("walk_thread_tsan_test: OK (threads exercised under stress; TSan not used)\n");
# endif
#else
    printf("walk_thread_tsan_test: OK (threads exercised under stress; TSan not used)\n");
#endif
    return 0;
}