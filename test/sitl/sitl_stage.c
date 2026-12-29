/*
 * sitl_stage.c: decoders to put behind the link (sitl.h, docs/sitl.md).
 *
 * "pipe:COMMAND" runs a program that reads windows from its standard input and writes what it read out of them to its standard output, all of it little endian:
 *   to it:   u32 "SITL", antennas, samples, 0; then each antenna's samples, i16 I and Q (12-bit scale)
 *   from it: u32 bursts found; each: four blocks of u32 code words, 0, u64 good (bit w: word w is right), 6912 bytes (144 a word)
 * One answer for each window, in their order. avatar_stream.c makes pictures of the blocks, as with the mod's own receiver.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#include "sitl.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "avatar_stream.h"

typedef struct {
    walk_sink     sink;
    avatar_stream stream;
    FILE         *to, *from;
    pid_t         child;
    int16_t      *x[4];
    size_t        n[4];
    int           ants;
    uint32_t      seq, tick, seen;    /* this window's time, and that of the last with a burst */
    uint64_t      samples;
    uint32_t      bytes, bursts;
} pipe_rx;

static const char *g_command;

static void *pipe_open(const walk_sink *sink) {
    pipe_rx *rx = calloc(1, sizeof *rx);
    int in[2], out[2];
    if (!rx || pipe(in) != 0 || pipe(out) != 0 || avatar_stream_init(&rx->stream, sink) != 0) return free(rx), NULL;
    rx->sink = *sink;
    signal(SIGPIPE, SIG_IGN);
    rx->child = fork();
    if (rx->child == 0) {
        dup2(in[0], 0), dup2(out[1], 1);
        close(in[0]), close(in[1]), close(out[0]), close(out[1]);
        execl("/bin/sh", "sh", "-c", g_command, (char *)NULL);
        _exit(127);
    }
    close(in[0]), close(out[1]);
    rx->to = fdopen(in[1], "wb"), rx->from = fdopen(out[0], "rb");
    return rx;
}

static void ask(pipe_rx *rx) {
    if (!rx->ants) return;
    const uint32_t head[4] = { 0x4c544953u, (uint32_t)rx->ants, (uint32_t)rx->n[0], 0 };
    uint32_t bursts = 0;
    int ok = fwrite(head, sizeof head, 1, rx->to) == 1;
    for (int a = 0; a < rx->ants; a++) ok &= rx->n[a] == rx->n[0] && fwrite(rx->x[a], 4, rx->n[a], rx->to) == rx->n[a];
    ok &= fflush(rx->to) == 0 && fread(&bursts, 4, 1, rx->from) == 1;
    for (uint32_t b = 0; ok && b < bursts; b++) {
        int any = 0;
        static struct { uint32_t words, none; uint64_t good; uint8_t data[AVATAR_BLOCK_BYTES_MAX]; } k[AVATAR_BLOCKS];
        ok = fread(k, sizeof k, 1, rx->from) == 1;
        const uint8_t *data[AVATAR_BLOCKS];
        int words[AVATAR_BLOCKS];
        uint64_t good[AVATAR_BLOCKS];
        for (int i = 0; i < AVATAR_BLOCKS; i++) data[i] = k[i].data, words[i] = (int)k[i].words, good[i] = k[i].good, any |= good[i] != 0, ok &= k[i].words <= 48;
        if (!ok) break;
        if (any) {
            if (rx->tick - rx->seen > AVATAR_GAP * 880195u) avatar_stream_gap(&rx->stream); /* the 122.88 MHz timer */
            rx->seen = rx->tick;
        }
        avatar_stream_burst(&rx->stream, data, words, good);
        rx->bursts += (uint32_t)any;
    }
    if (!ok) { fprintf(stderr, "sitl: the decoder program has ended or answers wrongly\n"); exit(3); }
    rx->samples += rx->n[0], rx->ants = 0;
    if (rx->samples < 5600000 || !rx->sink.telemetry) return;
    const walk_telemetry t = { .linked = rx->bursts > 0, .kbps = (int32_t)((rx->stream.video_bytes - rx->bytes) * 8ull * 22400u / rx->samples), .quality = rx->bursts ? 100 : 0,
                               .armed = rx->stream.said.armed };
    rx->sink.telemetry(rx->sink.ctx, &t);
    rx->samples = 0, rx->bursts = 0, rx->bytes = rx->stream.video_bytes;
}

static int pipe_iq(void *ctx, const walk_iq *iq) {
    pipe_rx *rx = ctx;
    if (rx->ants && iq->seq != rx->seq) ask(rx);
    if (rx->ants == 4) return -1;
    rx->seq = iq->seq, rx->tick = iq->tick;
    const int a = rx->ants++;
    rx->x[a] = realloc(rx->x[a], iq->samples * 4);
    memcpy(rx->x[a], iq->iq, iq->samples * 4);
    rx->n[a] = iq->samples;
    return 0;
}
static int pipe_dsp(void *ctx, const walk_dsp_result *r) { (void)ctx, (void)r; return -1; }
static void pipe_flush(void *ctx) { pipe_rx *rx = ctx; ask(rx), avatar_stream_flush(&rx->stream); }
static void pipe_close(void *ctx) {
    pipe_rx *rx = ctx;
    fclose(rx->to), fclose(rx->from);
    waitpid(rx->child, NULL, 0);
    for (int a = 0; a < 4; a++) free(rx->x[a]);
    avatar_stream_free(&rx->stream);
    free(rx);
}

const walk_receiver_ops *sitl_stage(const char *name) {
    static const walk_receiver_ops p = { .name = "pipe", .want = { .rate_hz = 22400000u, .antennas = 15 },
        .open = pipe_open, .push_iq = pipe_iq, .push_dsp = pipe_dsp, .flush = pipe_flush, .close = pipe_close };
    if (!strcmp(name, "c")) return walk_receiver_radio();
    if (strncmp(name, "pipe:", 5)) return NULL;
    g_command = name + 5;
    return &p;
}
