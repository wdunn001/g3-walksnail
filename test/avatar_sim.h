/*
 * avatar_sim.h: for tests: an Avatar burst made from docs/avatar/PROTOCOL.md, a radio path for it, and a floating-point receiver to compare the fixed-point one with.
 * All of it apart from service/avatar_phy.c and avatar_rx.c, but for the list O and the code's encoder of ar8030_ldpc.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_SIM_H
#define AVATAR_SIM_H

#include <complex.h>
#include <stdint.h>

#include "ar8030_phy.h"
#include "avatar_rx.h"

typedef double complex cpx;

typedef struct { uint64_t s; double spare; int has; } sim_rng;
double sim_uniform(sim_rng *r);
double sim_gauss(sim_rng *r);
uint8_t sim_byte(sim_rng *r);

void sim_fft(cpx *x, int n, int back); /* not scaled either way */

/* The four blocks' data bytes as before the scrambler, 144 a word; `out`: AVATAR_BURST samples each port, mean power 1 a port. ports 1: out[1] is not written. */
typedef struct { avatar_mod mod; int ports; uint8_t data[AVATAR_BLOCKS][AVATAR_BLOCK_BYTES_MAX]; } sim_burst;
void sim_random(sim_burst *b, sim_rng *r);
void sim_send(const sim_burst *b, sim_rng *header, cpx *out[2]);

enum { SIM_PATHS = 4 };
typedef struct {
    double snr_db;            /* a carrier's, at each antenna, on average over fading: all ports' power together */
    double carrier_hz, ppm;   /* the sender's carrier and sample clock against ours */
    double phase_noise;       /* RMS of a random walk's turn a symbol, radians */
    double dc;                /* of the noise's RMS */
    double level;             /* RMS of I and of Q in the converter's steps */
    double full;              /* the converter's largest number */
    int    at;                /* first sample of the start signal */
    double part;              /* and how far beyond that sample it is */
    int    paths;
    struct { double delay; double hz; cpx gain[AVATAR_ANTS][2]; } path[SIM_PATHS]; /* samples */
    double loud[AVATAR_ANTS]; /* noise power of an antenna, times */
} sim_path;
void sim_path_plain(sim_path *p, double snr_db);          /* one path, all gains 1 (port 1: j) */
void sim_receive(const sim_path *p, int ports, cpx *const in[2], sim_rng *r, int ants, avatar_ci16 *const *x, int n);

/* The receiver in floating point. Ideal parts can take the place of measured ones, to see what each costs. */
typedef struct {
    int know_time, know_channel; /* told where the burst is and what its carrier does; told the channel */
    int exact;                   /* soft bits by all points, not only the nearest ones */
    int sum_product;             /* the decoder: sum-product, else min-sum times 7/8 */
    int passes, wide, still;     /* still: one channel for a block, from its middle */
    int nearest;                 /* no filter: the nearest pilot place's channel */
} sim_float;
/* Code words right of the burst's */
int sim_float_receive(const sim_float *how, const sim_path *truth, const sim_burst *sent, int ants, const avatar_ci16 *const *x, int n, uint8_t good[AVATAR_BLOCKS][AVATAR_WORDS_MAX]);

#endif
