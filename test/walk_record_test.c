/*
 * walk_record_test.c — the recorder (walk_record.c, walk_feed.c) on the AP firmware in walk_radio_sim.h, which runs in a thread of its own:
 * plays bursts from docs/avatar/vectors one after the other into the ring and records them. test/walkiq_test.py looks at the files.
 *
 * walk_record_test all|bursts FORMAT ANTENNA PERIODS OUT.wiq VECTOR.cs8...
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "walk_radio_sim.h"

#include <pthread.h>
#include <time.h>
#include <unistd.h>

#include "walk_record.h"

enum { PERIOD = 160452, BURST = 119296, DEEP = 256 };

static int8_t *g_vec[32];
static int g_vecs, g_format, g_fault;
static volatile uint64_t g_begin;
static volatile int g_go;

static void air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
    if (g_go == 1) g_begin = sample + 450000u, g_go = 2; /* the radio looks at its ring for 16 ms first */
    for (uint32_t i = 0; i < n; i++) {
        const uint64_t s = sample + i;
        const uint64_t at = g_go && s >= g_begin ? (s - g_begin) % PERIOD : PERIOD;
        /* a little noise, which every antenna has of its own */
        uint64_t z = s * 0x9e3779b97f4a7c15ull;
        z = (z ^ z >> 30) * 0xbf58476d1ce4e5b9ull;
        const uint32_t h = (uint32_t)(z >> 32);
        for (unsigned a = 0; a < 4u; a++) for (unsigned c = 0; c < 2u; c++) out[i][2u * a + c] = (uint8_t)(int8_t)((int)(h >> (4u * a + 2u * c) & 3u) - 1);
        if (at < BURST) {
            const int8_t *v = g_vec[(s - g_begin) / PERIOD % (unsigned)g_vecs] + 2 * at;
            for (unsigned a = 0; a < 4u; a++) for (unsigned c = 0; c < 2u; c++) out[i][2u * a + c] = (uint8_t)v[c];
        }
        if (g_format == WALK_F_ONE16) {
            int16_t w[4];
            for (unsigned k = 0; k < 4u; k++) w[k] = (int16_t)((int8_t)out[i][k] * 16);
            memcpy(out[i], w, 8);
        }
    }
}

/* USB between the two threads. When it is full, the radio's time stands still. */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t moved;
    struct { uint8_t data[32768]; size_t n; } q[DEEP];
    unsigned first, n;
    int over, given;
    pthread_t thread;
} g_bus = { .lock = PTHREAD_MUTEX_INITIALIZER, .moved = PTHREAD_COND_INITIALIZER };

static void host(const uint8_t *data, size_t n) {
    pthread_mutex_lock(&g_bus.lock);
    while (g_bus.n == DEEP && !g_bus.over) pthread_cond_wait(&g_bus.moved, &g_bus.lock);
    if (!g_bus.over) {
        const unsigned i = (g_bus.first + g_bus.n++) % DEEP;
        memcpy(g_bus.q[i].data, data, n);
        g_bus.q[i].n = n;
        static unsigned count;
        if (g_fault && ++count == 40u) g_bus.q[i].n = 0; /* one that is lost */
    }
    if (g_bus.over) g_sim.end = 0;
    pthread_cond_broadcast(&g_bus.moved);
    pthread_mutex_unlock(&g_bus.lock);
}
static uint8_t g_word[256];
static uint32_t g_word_len;
static void ears(void) { /* the model asks now and then whether the host has said something */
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
    t.tv_sec += t.tv_nsec / 1000000000L, t.tv_nsec %= 1000000000L;
    int got = 0;
    pthread_mutex_lock(&g_bus.lock);
    while (!g_bus.n && !pthread_cond_timedwait(&g_bus.moved, &g_bus.lock, &t)) { }
    if (g_bus.n) {
        got = (int)g_bus.q[g_bus.first].n;
        memcpy(now, g_bus.q[g_bus.first].data, (size_t)got);
        g_bus.first = (g_bus.first + 1u) % DEEP, g_bus.n--;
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

int main(int argc, char **argv) {
    assert(argc > 6);
    setvbuf(stdout, NULL, _IOLBF, 0);
    const walk_record_how how = { .format = (uint32_t)atoi(argv[2]), .pick = (uint32_t)atoi(argv[3]), .follow = !strcmp(argv[1], "bursts"),
        .windows = !strcmp(argv[1], "bursts") ? (uint32_t)atoi(argv[4]) : (uint32_t)(atoi(argv[4]) * PERIOD / (int)(WALK_CHUNKS_MAX * WALK_CHUNK)) + 1u,
        .khz = 5805000u, .gain_db = WALK_GAIN_AUTO, .keep = 60 };
    g_format = (int)how.format;
    g_fault = getenv("LOSE_ONE") != NULL;
    for (int i = 6; i < argc; i++) {
        FILE *f = fopen(argv[i], "rb");
        g_vec[g_vecs] = malloc(2 * BURST);
        assert(f && fread(g_vec[g_vecs++], 2, BURST, f) == BURST);
        fclose(f);
    }
    sim_init(1ull * WALK_STREAM_WRAP - 200000u, 999u, air, host);
    if (how.format == WALK_F_ONE16) ((volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL)->ant_mask = 3u;
    assert(!pthread_create(&g_bus.thread, NULL, radio, NULL));
    const walk_port port = { NULL, port_read, port_write, port_close };
    FILE *f = fopen(argv[5], "wb");
    assert(f);
    walk_record_result r;
    const int st = walk_record(&port, &how, f, NULL, NULL, &r);
    assert(!fclose(f));
    printf("%s: %u windows, %llu bytes, bursts seen %u, failed %d, lost %u broken %u dropped %u cut %u skipped %u, waiting %u\n", argv[5], r.windows, (unsigned long long)r.bytes, r.bursts, r.failed,
           r.feed.lost, r.feed.broken, r.feed.dropped, r.feed.cut, r.feed.skipped, r.feed.most);
    assert(!st && r.windows == how.windows);
    if (!g_fault) assert(!r.feed.lost && !r.feed.broken && !r.feed.dropped && !r.feed.cut);

    /* and read again here */
    walk_window w = { .room = WALK_WINDOW_BYTES };
    walk_rec head;
    w.data = malloc(w.room);
    f = fopen(argv[5], "rb");
    assert(f && !walk_file_head(f, &head) && head.w[3] == 5805000u);
    uint32_t n = 0;
    uint64_t last = 0;
    int k;
    while ((k = walk_file_next(f, &w)) == 1) {
        assert(!n || walk_window_sample(&w) > last);
        last = walk_window_sample(&w);
        n++;
    }
    assert(k == 0 && n == how.windows);
    fclose(f);
    free(w.data);
    for (int i = 0; i < g_vecs; i++) free(g_vec[i]);
    return 0;
}
