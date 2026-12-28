/*
 * sitl.h: the Walksnail path in software from end to end (docs/sitl.md): a virtual video transmitter (sitl_vtx.c), the air (sitl_air.c), the radio's own
 * two programs on plain memory (../walk_radio_sim.h, sitl_l1c.c), and the goggles' side behind them (sitl_walk.c), with the decoder to be swapped (sitl_stage.c).
 *
 * Everything runs in simulated time and from one seed: the same options give the same run. For tests only. Nothing here sends anything.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef SITL_H
#define SITL_H

#include <stddef.h>
#include <stdint.h>

#include "../avatar_sim.h"
#include "walk_receiver.h"

#define SITL_HZ     22400000.0
#define SITL_PERIOD (7163.055e-6 * SITL_HZ) /* samples from one burst to the next */

/* ---- options: name=value, also at a time of the run: SECONDS:name=value ---- */
typedef struct {
    /* transmitter */
    double mod;             /* an avatar_mod */
    double ports;           /* pilots and data for 1 or 2 antennas */
    double both;            /* with 2: the second one is on */
    double fps;
    double answers;         /* bursts without video at first, as a VTX answers its goggles */
    double empty14;         /* 1: every 14th burst is empty and says the last number again */
    double copy3;           /* 1: a burst's last block is the third one again, as the reference sends it */
    double calls;           /* 0: the goggles that call it have fallen silent */
    double deaf;            /* how often it misses a call, and sends its last four blocks again */
    double lose;            /* how often a burst is not on air at all */
    double jitter_us;       /* RMS of a burst's start */
    double vtx_khz;         /* its channel */
    double osd;             /* screens a second */
    /* air */
    double snr;             /* dB, a carrier's at each antenna, mean over fading */
    double floor;           /* the receiver's noise at the most gain, dB of |x|^2 in 12-bit steps */
    double cfo;             /* Hz */
    double ppm;             /* the sample clock of the transmitter against ours; its bursts' distance is `pace` */
    double pace;            /* ppm: the clock of the goggles that call */
    double echo, echo_at;   /* a second path's amplitude, and samples */
    double fade_hz;         /* Doppler spread: paths fade on their own. 0: they stand still */
    double rice;            /* dB: what does not fade against what does */
    double doppler;         /* Hz, of the first path alone; the echo has it with the other sign */
    double dc;              /* of the noise's RMS */
    double phase_noise;     /* rad a symbol */
    double ant0, ant1, ant2, ant3; /* dB against snr */
    double clip;            /* samples are cut at so many 8-bit steps: 127 */
    double beacon;          /* dB against the burst: the calling goggles, 1288 us before it. -200: none */
    double cw, cw_khz;      /* dB against the burst, a carrier beside the centre */
    double wifi, wifi_duty; /* dB against the burst: noise of some 100 us, and the part of the time */
    double other, other_ppm;/* dB against the burst: another transmitter on the channel, and its pace */
    /* radio and goggles */
    double rx_khz;          /* the tuned channel. Another one: the receiver is ended and begun again, as the shell does it */
    double gain;            /* dB, or 1000: the radio's own control */
    double format, pick;    /* enum walk_format */
    double usb;             /* MB/s */
    double host_ms;         /* a window keeps the decoder busy for so long */
    double keep;            /* windows that may wait for it */
    double dsp;             /* 1: the radio's DSP decodes, once the C receiver has told how the signal is made. Only in one run from the beginning */
    double dsp_slow;        /* times slower than docs/avatar/DSP.md has it */
    double usb_lose;        /* transfers that do not arrive */
    /* the run */
    double bursts;          /* until so many were due */
    double seed;
} sitl_cfg;

/* 0: taken. `text` may have a time before it, then *at is set, else -1 */
int  sitl_cfg_set(sitl_cfg *c, const char *text, double *at);
void sitl_cfg_usual(sitl_cfg *c);

/* ---- the video that is sent, over and over ---- */
typedef struct { size_t at, len; uint64_t hash; int picture; } sitl_nal; /* with its start code; hash: of what follows it */
typedef struct {
    uint8_t  *bytes;
    size_t    len;
    sitl_nal *nal;
    int       nals, pictures;
    size_t   *picture_end;
    int      *picture_nals;
    uint8_t  *key;
} sitl_video;
int  sitl_video_load(sitl_video *v, const char *name); /* 0, or -1 */
int  sitl_nals(const uint8_t *p, size_t n, sitl_nal *out, int max); /* splits Annex B */

/* ---- the transmitter ---- */
typedef struct {
    int       number;               /* of the burst since it began */
    int       on;                   /* 0: nothing on air */
    sim_burst b;
    int       words;                /* a block */
    int       empty;                /* one that only fills a place in the row */
    int       again;                /* the last four blocks once more */
} sitl_burst;

typedef struct {
    const sitl_video *v;
    sim_rng  rng;
    uint8_t  seq;                   /* the next block's */
    int      number, answers, silent_since, was_on;
    int anew;                     /* it was silent: what the camera made meanwhile is dropped */
    uint64_t sent;                  /* video bytes, over all rounds */
    uint64_t due;                   /* and that the camera has made */
    double   camera, osd_due, said_due;  /* seconds */
    uint8_t  user[4096];            /* messages that wait */
    size_t   user_n;
    struct { uint8_t data[AVATAR_BLOCK_BYTES_MAX]; int words, empty; avatar_mod mod; } last[AVATAR_BLOCKS];
    int      lasts;
    uint32_t screens;
    walk_osd_screen osd[64];        /* the last ones sent, by number % 64 */
    double   osd_at[64];
    uint32_t osd_counter;
} sitl_vtx;
void sitl_vtx_init(sitl_vtx *x, const sitl_video *v, uint64_t seed);
/* What it sends at `now` (seconds) */
void sitl_vtx_burst(sitl_vtx *x, const sitl_cfg *c, double now, sitl_burst *out);
/* A block as section 10.1 has it: every part with its header */
void sitl_block(uint8_t *out, int words, uint8_t seq, const uint8_t *user, size_t un, const uint8_t *video, size_t vn);

/* ---- the air ---- */
typedef struct sitl_air sitl_air;
sitl_air *sitl_air_new(uint64_t from, uint64_t seed, const char *beacons); /* from: the first sample asked for */
void sitl_air_free(sitl_air *a);
void sitl_air_tune(sitl_air *a, double khz); /* what 0 Hz is. Channels 20 MHz away and more are not heard */
/* A burst of `ports` signals of n samples each, mean power 1, whose first sample lies at `at`. gain: amplitude. own: the followed one, with the options' paths */
void sitl_air_add(sitl_air *a, const sitl_cfg *c, cpx *const *x, int ports, int n, double at, double gain, int own);
void sitl_air_beacon(sitl_air *a, const sitl_cfg *c, double at);
/* The next n samples as the ring has them. steps: the gain steps, 2 dB each, on: the antennas that run */
void sitl_air_take(sitl_air *a, const sitl_cfg *c, uint32_t n, const uint8_t steps[4], int sixteen, uint8_t (*out)[8]);

/* ---- the radio's L1C program ---- */
void sitl_l1c_boot(void);           /* the memory is there */
void sitl_l1c_run(void);            /* once round its main loop */

/* ---- the decoder ---- */
/* By name: "c", the receiver that the mod has; "pipe:COMMAND", another program that gets the bursts' samples and gives blocks (docs/sitl.md); "null" */
const walk_receiver_ops *sitl_stage(const char *name);

#endif
