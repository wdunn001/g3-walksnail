/*
 * avatar_dsp_stage.h: what the loader leaves for the AP firmware about the DSP's image and tables in shared memory: how long they are and their sums. Without it,
 * or if something does not add up, the DSP is not started. It lies behind the boot program, at the end of the page.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_DSP_STAGE_H
#define AVATAR_DSP_STAGE_H

#include <stdint.h>

#include "../gen/tg_walksnail_contract.h"
#include "avatar_dsp_map.h"

#define AVATAR_STAGE_AT     ((uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE + 0x1000u - 64u)
#define AVATAR_STAGE_MAGIC  0x47534457u /* "WDSG" */

enum { AVATAR_STAGE_BOOT, AVATAR_STAGE_IMAGE, AVATAR_STAGE_TABLES, AVATAR_STAGE_PARTS };
typedef struct {
    uint32_t magic, bytes[AVATAR_STAGE_PARTS], sum[AVATAR_STAGE_PARTS], rsv[8], check; /* check: the sum of what is before it */
} avatar_dsp_stage;
_Static_assert(sizeof(avatar_dsp_stage) == 64, "the page's end");

/* Where each part lies, and how long it is with the program this was built for */
static inline uint32_t avatar_stage_at(int part) {
    return part == AVATAR_STAGE_BOOT ? (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE : part == AVATAR_STAGE_IMAGE ? (uint32_t)TG_S2DSP_DSP_IMAGE_BASE : (uint32_t)TG_S2DSP_DSP_TABLES_BASE;
}
static inline uint32_t avatar_stage_bytes(int part) {
    return part == AVATAR_STAGE_BOOT ? AD_BOOT_BYTES : part == AVATAR_STAGE_IMAGE ? AD_IMAGE_BYTES : AD_TABLES_BYTES;
}
/* The sum goes on from `sum`, which is 0 at first */
static inline uint32_t avatar_stage_sum(uint32_t sum, const volatile uint32_t *w, uint32_t words) {
    for (uint32_t i = 0u; i < words; i++) sum = (sum << 5 | sum >> 27) + (w[i] ^ 0x9e3779b9u);
    return sum;
}

#endif
