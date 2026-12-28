/*
 * walk_gain.h — receive gain control for bursts, run by the radio's L1C once a window.
 *
 * The AP says where the next window is, and the host puts windows where the bursts are. So the goggles that call the video
 * transmitter, which may be near and loud, do not count, and the gain changes behind a burst and not within it.
 * The levels are upstream's (fpvos_rx_gain.h), measured there with 16-bit samples of another waveform.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef WALK_GAIN_H
#define WALK_GAIN_H

#include <stdint.h>

#include "fpvos_rx_gain.h"

#define WALK_GAIN_LOOKS     8u   /* ms of a window, at most */
#define WALK_GAIN_QUIET     3u   /* windows in a row that are too quiet, before it goes up */

/* The middle one of n, the lower of two. Half a window may lie outside a burst or have a stranger's in it. */
static inline uint32_t walk_gain_middle(const uint32_t *p, uint32_t n) {
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t less = 0u, same = 0u;
        for (uint32_t k = 0u; k < n; k++) less += p[k] < p[i], same += p[k] == p[i];
        if (less <= (n - 1u) / 2u && less + same > (n - 1u) / 2u) return p[i];
    }
    return 0u;
}

/* The gain step for the next window: `step` steps of 2 dB below the most, `power` is this window's */
static inline uint32_t walk_gain_next(uint8_t *quiet, uint32_t step, uint32_t power, uint32_t least_gain) {
    if (power > FPVOS_GAIN_HIGH) {
        *quiet = 0u;
        if (power > FPVOS_GAIN_CLIP) step += 4u;
        else for (; power > FPVOS_GAIN_TARGET; power = power / 8u * 5u) step++;
        return step > least_gain ? least_gain : step;
    }
    if (power >= FPVOS_GAIN_LOW) {
        *quiet = 0u;
        return step;
    }
    if (*quiet < WALK_GAIN_QUIET) (*quiet)++;
    if (*quiet < WALK_GAIN_QUIET) return step;
    return step < 2u ? 0u : step - 2u;
}

#endif /* WALK_GAIN_H */
