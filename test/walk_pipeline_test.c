/*
 * walk_pipeline_test.c — a recorded HEVC file through the file receiver and the pipeline, with a stand-in for the
 * video plane: every byte arrives, one picture per access unit, at the file's own size.
 *
 * usage: walk_pipeline_test FILE WIDTH HEIGHT PICTURES [...]
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "walk_pipeline.h"

/* ---- the video plane ---- */
static struct { int opened, closed, width, height, pictures; uint8_t *bytes; size_t len, cap; uint64_t pts; } V;

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui, int strips) {
    assert(codec == FPVOS_CODEC_HEVC && hide_gui == 1 && strips == 1);
    V.opened++;
    V.width = width;
    V.height = height;
    return (fpvos_video_out *)&V;
}
void fpvos_video_close(fpvos_video_out *v) { assert(v == (fpvos_video_out *)&V); V.closed++; }
void fpvos_video_show_ui(fpvos_video_out *v, int show) { (void)v; (void)show; }
int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us) {
    assert(v == (fpvos_video_out *)&V && len > 4 && !au[0] && !au[1] && (au[2] == 1 || (!au[2] && au[3] == 1)));
    assert(!V.pictures || pts_us > V.pts);
    V.pts = pts_us;
    assert(V.len + len <= V.cap);
    memcpy(V.bytes + V.len, au, len);
    V.len += len;
    V.pictures++;
    return 0;
}
void fpvos_osd_link_screen(fpvos_osd_link *l, const walk_osd_screen *s) { (void)l; (void)s; }

static uint64_t g_now;
static uint64_t now_us(void) { return g_now += 1000; }

static void play(const uint8_t *data, size_t len, size_t piece, int width, int height, int pictures) {
    walk_pipeline p;
    walk_pipeline_init(&p, NULL, 0, now_us);
    const walk_sink sink = walk_pipeline_sink(&p);
    const walk_receiver_ops *ops = walk_receiver_file();
    void *rx = ops->open(&sink);
    assert(rx);
    memset(&V.opened, 0, sizeof V.opened);
    V.closed = V.pictures = 0;
    V.len = 0;
    for (size_t at = 0; at < len; at += piece) {
        const walk_dsp_result r = { .type = WALK_DSP_HEVC_BYTES, .data = data + at, .len = len - at < piece ? len - at : piece };
        assert(ops->push_dsp(rx, &r) == 0);
    }
    ops->flush(rx);
    ops->close(rx);
    walk_pipeline_close(&p);
    assert(V.opened == 1 && V.closed == 1 && V.width == width && V.height == height);
    assert(V.pictures == pictures && (int)p.submitted == pictures && !p.dropped && !p.failed);
    assert(V.len == len && !memcmp(V.bytes, data, len));
}

int main(int argc, char **argv) {
    assert(argc > 1 && (argc - 1) % 4 == 0);
    for (int a = 1; a < argc; a += 4) {
        FILE *f = fopen(argv[a], "rb");
        assert(f && fseek(f, 0, SEEK_END) == 0);
        const long n = ftell(f);
        rewind(f);
        uint8_t *data = malloc((size_t)n);
        V.bytes = realloc(V.bytes, (size_t)n);
        V.cap = (size_t)n;
        assert(n > 0 && data && V.bytes && fread(data, 1, (size_t)n, f) == (size_t)n);
        fclose(f);
        static const size_t piece[] = { 1, 3, 4096, 1u << 24 }; /* start codes cut anywhere */
        for (size_t i = 0; i < sizeof piece / sizeof piece[0]; i++)
            play(data, (size_t)n, piece[i], atoi(argv[a + 1]), atoi(argv[a + 2]), atoi(argv[a + 3]));
        free(data);
    }
    /* what a receiver does not take, it says */
    walk_pipeline p;
    walk_pipeline_init(&p, NULL, 0, now_us);
    const walk_sink sink = walk_pipeline_sink(&p);
    const walk_receiver_ops *radio = walk_receiver_radio();
    void *rx = radio->open(&sink);
    assert(rx);
    const walk_dsp_result bytes = { .type = WALK_DSP_HEVC_BYTES, .data = (const uint8_t *)"x", .len = 1 };
    const int16_t iq[2] = { 0, 0 };
    const walk_iq block = { .iq = iq, .samples = 1, .rate_hz = radio->want.rate_hz };
    assert(radio->push_dsp(rx, &bytes) == -1 && radio->push_iq(rx, &block) == -1);
    assert(radio->want.rate_hz == 22400000u);
    radio->close(rx);
    walk_pipeline_close(&p);
    free(V.bytes);
    printf("walk_pipeline_test: OK\n");
    return 0;
}
