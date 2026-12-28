/*
 * walk_bridge.h — all that goes between the goggles' CPU and our AP firmware over USB, shared by both ends.
 *
 * Reading memory, tuning the receiver, and samples from the receiver's ring. There is no command that writes memory or a
 * register, and none that sends anything on the air. A command is added here or it does not exist: the host does not send
 * other ones and the AP answers none.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_BRIDGE_H
#define WALK_BRIDGE_H

#include <stdint.h>

#define FPVS_MAGIC          0x53565046u
#define FPVS_CMD_RDSHM      2u   /* a0: address, a1: bytes */
#define FPVS_CMD_TUNE_5G    4u   /* a0: nf = MHz - 3186, or kHz; a1: bandwidth code, 5: 22.4 MS/s, | WALK_TUNE_* */
#define FPVS_CMD_STREAM     23u  /* a0: enum walk_stream_op, a1: bytes behind this header (walk_stream.h) */

#define WALK_TUNE_QUAD      0x1000u /* all four antennas, 8 bits; else antennas 0 and 1 at 16 */
#define WALK_TUNE_GAIN(db)  (((uint32_t)((db) + 64) & 0xffu) << 16) /* the gain stays there: -41 to 45 dB. Without: gain control */

static inline int32_t walk_tune_gain(uint32_t a1, int32_t automatic) {
    const uint32_t g = (a1 >> 16) & 0xffu;
    return g ? (int32_t)g - 64 : automatic;
}

#define WALK_READ_MAX       4096u

static inline int walk_cmd_allowed(uint32_t cmd) {
    return cmd == FPVS_CMD_RDSHM || cmd == FPVS_CMD_TUNE_5G || cmd == FPVS_CMD_STREAM;
}

/* What may be read: SHARERAM and the L1C's memories, no peripheral registers */
static inline int walk_read_allowed(uint32_t addr, uint32_t len) {
    static const struct { uint32_t from, to; } k[] = {
        { 0x71000000u, 0x71050000u },  /* L1C ITCM */
        { 0x71200000u, 0x71290000u },  /* L1C DTCM */
        { 0x73000000u, 0x73400000u },  /* SHARERAM */
    };
    if (!len || len > WALK_READ_MAX || (addr & 3u) || (len & 3u)) return 0;
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++)
        if (addr >= k[i].from && addr <= k[i].to - len) return 1;
    return 0;
}

#endif /* WALK_BRIDGE_H */
