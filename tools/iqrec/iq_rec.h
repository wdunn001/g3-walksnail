/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* IQ recorder: radio frames to SD card — derived from OpenOFDM view/iq_rec.h; see ATTRIBUTION.md */
#ifndef FPVOS_IQ_REC_H
#define FPVOS_IQ_REC_H

#include <stddef.h>
#include <stdint.h>

#define IQ_REC_RAM_MB    48u
#define IQ_REC_CHUNK     (8u << 20)
#define IQ_REC_LOG_US    2000000u
#define IQ_REC_GAINS     4096
#define IQ_REC_RATE_HZ   22400000u   /* Walksnail Avatar's sample rate; not measured on the goggles */

typedef struct {
    const char *dir; /* NULL → IQREC_CARD_MOUNT "/FPVOS" */
    int         any_disk;
    uint32_t    ram_mb;
    uint32_t    chunk;
    uint64_t    part_bytes;
    uint32_t    rate_hz;
    int         freq_mhz, ant, gain_db, gain_auto, nco_500k;
    int         receive_only; /* logged in sidecar; recorder must not transmit */
    const char *ant_name, *engine;
} iq_rec_cfg_t;

enum { IQ_REC_OFF, IQ_REC_WAITING, IQ_REC_ON, IQ_REC_ENDING, IQ_REC_FAILED };

typedef struct {
    int      state;
    int      number;
    uint64_t frames, samples;
    uint64_t dropped_frames, dropped_samples;
    uint64_t radio_lost;
    uint64_t written, queued_max;
    uint64_t ram;
    uint32_t write_max_us, gain_changes;
    char     why[96];
} iq_rec_stats_t;

int  iq_rec_begin(const iq_rec_cfg_t *cfg);
int  iq_rec_put(const uint8_t *frame, size_t len, int gain_db);
void iq_rec_end(void);
int  iq_rec_wait(int ms);
void iq_rec_stats(iq_rec_stats_t *s);
int64_t iq_rec_card_free(void);

#endif