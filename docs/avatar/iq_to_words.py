#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Turns bursts at 22.4 MS/s (cf32 or cs8) into the 64-bit word files that the reference tools read (20 MS/s, two antennas).

  iq_to_words.py IN OUT.u64 [--words N] [--start US] [--offset MHZ] [--snr DB] [--seed N] [--count N]

One shot per burst. --start: microseconds of the burst body before the shot begins. Word: antenna A I in bits 0..11, Q 12..23,
antenna B Q in 32..43, I 44..55, 12 bit signed. --snr is measured over the occupied 18.9 MHz."""
import argparse
import numpy as np
from avatar_model import BURST, START, load

p = argparse.ArgumentParser(); p.add_argument('src'); p.add_argument('dst')
p.add_argument('--words', type=int, default=114688); p.add_argument('--start', type=float, default=0); p.add_argument('--offset', type=float, default=0)
p.add_argument('--snr', type=float, default=40); p.add_argument('--seed', type=int, default=1); p.add_argument('--count', type=int, default=1)
a = p.parse_args(); rng = np.random.default_rng(a.seed); x = load(a.src); out = []
for b in range(len(x) // BURST):
    for _ in range(a.count):
        body = x[b * BURST + START:(b + 1) * BURST]; body = body / np.sqrt(np.mean(abs(body) ** 2)); n = len(body) * 25 // 28       # FFT resampling, exact for a band-limited signal
        F = np.fft.fft(np.r_[body, np.zeros(28 * 100)]); m = len(F) * 25 // 28; h = m // 2
        y = np.fft.ifft(np.r_[F[:h], F[-(m - h):]]) * m / len(F); lead = 2000 if a.start == 0 else 0; z = np.zeros(a.words, complex)
        y = y[int(a.start * 20):][:a.words - lead - 64]; z[lead:lead + len(y)] = y; z *= np.exp(2j * np.pi * a.offset / 20 * np.arange(a.words))
        w = []
        for turn in (1, .8 * np.exp(1.7j)):
            noise = rng.normal(size=(a.words, 2)) @ [1, 1j] * 10 ** (-a.snr / 20) * (2048 / 1728 * 25 / 28 * .5) ** .5
            v = np.round((z * turn + noise) * 200); w.append([(np.clip(q, -2048, 2047).astype(np.int64) & 4095).astype(np.uint64) for q in (v.real, v.imag)])
        s = [np.uint64(q) for q in (12, 32, 44)]
        out.append(w[0][0] | w[0][1] << s[0] | w[1][1] << s[1] | w[1][0] << s[2])
np.concatenate(out).tofile(a.dst)
