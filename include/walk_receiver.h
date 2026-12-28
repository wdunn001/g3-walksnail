/*
 * walk_receiver.h — the boundary between the mod's shell and a receiver for one waveform.
 *
 * The shell has the radio, the video plane, the OSD overlay, the session and the safety machinery. A receiver takes
 * what was captured (IQ) or what the DSP made of it, and hands back HEVC access units, OSD screens and telemetry.
 * There is nothing here to transmit with, and there must not be: see docs/architecture.md.
 *
 * service/avatar_receiver.c is the Avatar's, service/walk_receiver_file.c plays a recorded HEVC file through the same path, and
 * service/walk_receiver_null.c takes nothing, for tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_RECEIVER_H
#define WALK_RECEIVER_H

#include <stddef.h>
#include <stdint.h>

#define WALK_OSD_COLS 53
#define WALK_OSD_ROWS 20

/* One OSD screen as DJI's HD canvas has it. attr: the font page in the lowest two bits. */
typedef struct {
    uint8_t cell[WALK_OSD_ROWS][WALK_OSD_COLS];
    uint8_t attr[WALK_OSD_ROWS][WALK_OSD_COLS];
} walk_osd_screen;

/* What the link does, for DJI's own bitrate and signal display */
typedef struct {
    int     linked;       /* 0: nothing is heard */
    int32_t kbps;         /* video data rate */
    int32_t quality;      /* 0..100, signal bars */
    int32_t armed;        /* -1: not known, 0, 1 */
} walk_telemetry;

/* One block of captured IQ of one antenna */
typedef struct {
    const int16_t *iq;     /* interleaved I, Q */
    size_t         samples; /* complex samples */
    uint32_t       rate_hz;
    uint32_t       tick;    /* the goggles' 122.88 MHz timer at the first sample */
    uint32_t       seq;     /* rising by 1; a gap means blocks were lost */
    uint8_t        antenna; /* 0..3 */
} walk_iq;

/* Something the DSP made of the IQ; `type` is the receiver's own, from WALK_DSP_USER on */
enum { WALK_DSP_HEVC_BYTES = 1, WALK_DSP_USER = 0x100, WALK_DSP_AVATAR = WALK_DSP_USER /* a block and its record: WALK_BLOCK_MAGIC in walk_stream.h */ };

typedef struct {
    uint32_t       type;
    const uint8_t *data;
    size_t         len;
    uint32_t       tick;
} walk_dsp_result;

/* Where a receiver's output goes. Called from within push_iq(), push_dsp() and flush(); the data is only good during the call. */
typedef struct {
    void *ctx;
    /* One HEVC access unit, Annex-B with start codes. keyframe: it can be decoded without earlier ones */
    void (*access_unit)(void *ctx, const uint8_t *au, size_t len, int keyframe);
    void (*osd)(void *ctx, const walk_osd_screen *screen);
    void (*telemetry)(void *ctx, const walk_telemetry *t);
} walk_sink;

/* What a receiver wants of the radio */
typedef struct {
    uint32_t rate_hz;      /* sample rate of the capture */
    uint8_t  antennas;     /* mask */
} walk_radio_want;

typedef struct {
    const char     *name;
    walk_radio_want want;
    void *(*open)(const walk_sink *sink);                  /* NULL: it cannot */
    int   (*push_iq)(void *rx, const walk_iq *iq);         /* 0: taken, -1: not something it takes */
    int   (*push_dsp)(void *rx, const walk_dsp_result *r); /* the same */
    uint32_t (*dsp_how)(void *rx);                         /* the signal as WALK_DSP_* of walk_stream.h, for a DSP to take over; 0: not known, or not for a DSP. May be NULL */
    void  (*flush)(void *rx);                              /* no more comes: what is held back goes out */
    void  (*close)(void *rx);
} walk_receiver_ops;

/* The receiver for the radio, and the one for a recorded file (WALK_DSP_HEVC_BYTES, in any pieces) */
const walk_receiver_ops *walk_receiver_radio(void);
const walk_receiver_ops *walk_receiver_file(void);

#endif /* WALK_RECEIVER_H */
