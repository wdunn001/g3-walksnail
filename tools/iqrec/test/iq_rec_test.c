/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host tests for tools/iqrec — derived from OpenOFDM test/iq_rec_test.c */
#include "../iq_pack.h"
#include "../iq_rec.c"
#include <dirent.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int fails;
#define CHECK(c)                                                                                                       \
    do {                                                                                                               \
        if (!(c)) {                                                                                                    \
            printf("FAIL line %d: %s\n", __LINE__, #c);                                                                \
            fails++;                                                                                                   \
        }                                                                                                              \
    } while (0)

static int sat8(int v) { return v < -128 ? -128 : v > 127 ? 127 : v; }

static void test_pack(void)
{
    enum { N = 1001 };
    static uint32_t ring[2 * N];
    static uint8_t out[2 * N + 8];
    uint32_t seed = 12345u;
    int16_t I[N], Qv[N];
    for (int k = 0; k < N; k++) {
        seed = seed * 1103515245u + 12345u;
        I[k] = (int16_t)((int32_t)(seed >> 8) % 4096 - 2048);
        seed = seed * 1103515245u + 12345u;
        Qv[k] = (int16_t)((int32_t)(seed >> 8) % 4096 - 2048);
        if (k == 7) {
            I[k] = 32767;
            Qv[k] = -32768;
        }
        ring[2 * k] = (uint16_t)I[k] | ((uint32_t)(uint16_t)Qv[k] << 16);
        ring[2 * k + 1] = 0xdeadbeefu;
    }
    for (uint32_t sh = 0; sh <= 9; sh++) {
        memset(out, 0x5a, sizeof out);
        const uint32_t pk = iqp_pack_iq88(ring, N, sh, out);
        const uint32_t s = sh > IQP_SHIFT_MAX_IQ88 ? IQP_SHIFT_MAX_IQ88 : sh;
        int bad = 0;
        uint32_t want_pk = 0;
        for (int k = 0; k < N; k++) {
            bad += (int8_t)out[2 * k] != sat8(I[k] >> s) || (int8_t)out[2 * k + 1] != sat8(Qv[k] >> s);
            if (k % 16 == 0) {
                const uint32_t a = (uint32_t)abs(I[k]), b = (uint32_t)abs(Qv[k]);
                want_pk = a > want_pk ? a : want_pk;
                want_pk = b > want_pk ? b : want_pk;
            }
        }
        CHECK(bad == 0);
        CHECK(pk == want_pk);
    }
    CHECK(iqp_payload_bytes(IQP_FMT_IQ88_22M, 15864u) == 31728u);
    CHECK(IQP_IS_IQ88(IQP_FMT_IQ88_22M));
}

#define FN 4000u
static uint8_t g_frame[sizeof(struct iqp_frame_hdr) + 2u * FN];

static size_t make_frame(uint16_t seq, uint32_t lost, uint8_t shift)
{
    struct iqp_frame_hdr h = { IQP_MAGIC, seq, IQP_FMT_IQ88_22M, shift, FN, 900u, lost };
    memcpy(g_frame, &h, sizeof h);
    for (uint32_t k = 0; k < 2u * FN; k++)
        g_frame[sizeof h + k] = (uint8_t)(seq * 7u + k);
    return sizeof g_frame;
}

static uint64_t wait_state(int want, int ms)
{
    iq_rec_stats_t s;
    for (int i = 0; i < ms; i++) {
        iq_rec_stats(&s);
        if (s.state == want)
            return 1;
        usleep(1000);
    }
    return 0;
}

static uint8_t *slurp(const char *path, size_t *n)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        *n = 0;
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    const long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc((size_t)len + 1);
    *n = fread(b, 1, (size_t)len, f);
    fclose(f);
    return b;
}

/* The parts in order are one stream (a part ends where a write ends, not a frame): the frames as they went in, their
 * payload unchanged, `lost` counting every gap */
static void read_back(const char *dir, uint64_t frames, uint64_t samples)
{
    uint8_t *all = NULL;
    size_t len = 0;
    int parts = 0;
    for (;; parts++) {
        char path[512];
        if (parts)
            snprintf(path, sizeof path, "%s/IQ_0001_%d.iqp", dir, parts + 1);
        else
            snprintf(path, sizeof path, "%s/IQ_0001.iqp", dir);
        size_t n;
        uint8_t *b = slurp(path, &n);
        if (!b)
            break;
        all = realloc(all, len + n);
        memcpy(all + len, b, n);
        len += n;
        free(b);
    }
    CHECK(parts > 1);
    CHECK(len == frames * sizeof g_frame);
    uint64_t ns = 0;
    int bad = 0;
    for (size_t at = 0; at + sizeof g_frame <= len; at += sizeof g_frame) {
        struct iqp_frame_hdr h;
        memcpy(&h, all + at, sizeof h);
        bad += h.magic != IQP_MAGIC || h.n != FN;
        for (uint32_t k = 0; k < 2u * FN; k++)
            bad += all[at + sizeof h + k] != (uint8_t)(h.seq * 7u + k);
        ns += (uint64_t)h.lost + h.n;
    }
    CHECK(bad == 0);
    CHECK(ns == samples);
    free(all);
}

int main(void)
{
    test_pack();

    char dir[256], path[512]; /* dir (256) + '/' + NAME_MAX (255) */
    const char *tmp = getenv("TMPDIR");
    snprintf(dir, sizeof dir, "%s/iq_rec_XXXXXX", tmp && *tmp ? tmp : "/tmp");
    if (!mkdtemp(dir)) {
        perror("mkdtemp");
        return 1;
    }
    iq_rec_cfg_t cfg = { .dir = dir,
                         .any_disk = 1,
                         .ram_mb = 1,
                         .chunk = 64u << 10,
                         .part_bytes = 300u << 10,
                         .rate_hz = IQ_REC_RATE_HZ,
                         .freq_mhz = 5839,
                         .ant = 1,
                         .gain_db = 12,
                         .gain_auto = 1,
                         .receive_only = 1,
                         .nco_500k = 0,
                         .ant_name = "ring 1",
                         .engine = "test" };

    CHECK(iq_rec_put(g_frame, make_frame(0, 0, 4), 12) == 0);
    CHECK(iq_rec_begin(&cfg) == 0);
    CHECK(wait_state(IQ_REC_ON, 3000));

    uint64_t want_samples = 0;
    uint16_t seq = 0;
    for (int i = 0; i < 60; i++) {
        const uint32_t lost = i == 0 ? 777u : i == 30 ? 1000u : 0u;
        CHECK(iq_rec_put(g_frame, make_frame(seq++, lost, (uint8_t)(i < 40 ? 4 : 3)), i < 20 ? 12 : 6) == 1);
        want_samples += FN + (i ? lost : 0u);
        if (i % 8 == 7)
            usleep(2000);
    }
    __atomic_store_n(&g_iq_hold, 1, __ATOMIC_RELEASE);
    usleep(30000);
    int queued = 0, dropped = 0;
    uint64_t dropped_n = 0;
    for (int i = 0; i < 200; i++) {
        const uint32_t lost = i == 150 ? 50u : 0u;
        const int r = iq_rec_put(g_frame, make_frame(seq++, lost, 4), 6);
        if (r == 1) {
            queued++;
            want_samples += FN + lost;
        } else if (r == -1) {
            dropped++;
            dropped_n += FN + lost;
        }
    }
    CHECK(dropped > 0 && queued > 0);
    __atomic_store_n(&g_iq_hold, 0, __ATOMIC_RELEASE);
    usleep(50000);
    for (int i = 0; i < 10; i++) {
        CHECK(iq_rec_put(g_frame, make_frame(seq++, 0, 4), 9) == 1);
        want_samples += FN;
    }
    want_samples += dropped_n;
    iq_rec_end();
    CHECK(iq_rec_wait(5000) == 0);
    iq_rec_stats_t s;
    iq_rec_stats(&s);
    CHECK(s.frames == (uint64_t)(70 + queued));
    CHECK(s.samples == want_samples);
    CHECK(s.gain_changes == 2);
    CHECK(s.write_max_us > 0);
    read_back(dir, s.frames, s.samples);

    snprintf(path, sizeof path, "%s/IQ_0001.json", dir);
    size_t jn;
    char *j = (char *)slurp(path, &jn);
    CHECK(j && strstr(j, "\"format\": \"fpvos-iqp-1\""));
    CHECK(j && strstr(j, "\"sample_format\": \"IQ88_22M\""));
    CHECK(j && strstr(j, "\"rate_hz\": 22400000"));
    CHECK(j && strstr(j, "\"receive_only\": true"));
    free(j);

    if (!getenv("IQ_REC_KEEP")) {
        DIR *d = opendir(dir);
        struct dirent *e;
        while (d && (e = readdir(d))) {
            if (e->d_name[0] == '.')
                continue;
            snprintf(path, sizeof path, "%s/%s", dir, e->d_name);
            unlink(path);
        }
        if (d)
            closedir(d);
        rmdir(dir);
    }

    printf(fails ? "%d FAILED\n" : "iq_rec_test: ok\n", fails);
    return fails ? 1 : 0;
}