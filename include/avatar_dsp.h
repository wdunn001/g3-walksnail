/*
 * avatar_dsp.h: a block as the radio's DSP leaves it (dsp/ceva/build_avatar_dsp.py) to data bytes as avatar_rx.h has them.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_DSP_H
#define AVATAR_DSP_H

#include <stdint.h>

enum { AVATAR_DSP_PAIR = 384, AVATAR_DSP_HEAD = 64 }; /* bytes of a pair of code words, and of those before its data */

/* Words p and p + pairs are pair p's. `good`: bit w: all checks of word w hold, as the radio says. data: 144 bytes a word, the scrambler taken off, zeros for words
 * that are not good. Returns those that are; a word without a single 1 is not, whatever is said of it: no signal looks like that to the decoder (avatar_rx.c, silent()) */
uint64_t avatar_dsp_block(const uint8_t *body, int pairs, uint64_t good, uint8_t *data);

/* The tables that the DSP takes from shared memory, AD_TABLES_BYTES (avatar_dsp_map.h). 0: made, -1: no memory */
int avatar_dsp_tables(uint32_t *to);

#endif
