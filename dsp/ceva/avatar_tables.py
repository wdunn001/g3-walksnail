#!/usr/bin/env python3
"""
avatar_tables.py: include/avatar_tables.h, the constants of the Avatar receiver that come out of a calculation: a circle for turning, and the channel filter.
The header is committed, so that the C code and a DSP image have the same bits whatever machine builds them.

  avatar_tables.py            write it
  avatar_tables.py --check    compare it with what is there

The channel filter (avatar_rx.h): pilots seen over some symbols give the channel at every third carrier, 576 places 3 j - 862. A carrier's channel is the weighted
sum of the 13 places around it, the best linear estimate for echoes spread evenly over SPAN samples (delays beside it are cut off, and with them their noise) at
SNR_DB, scaled to pass a flat channel unchanged. Near the band's ends the 13 last places are taken and the weights are others.

SPDX-License-Identifier: AGPL-3.0-or-later
"""
import argparse
import sys
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[2] / "include" / "avatar_tables.h"
TAPS, PLACES, TONES = 13, 576, 1728
SPAN, SNR_DB = 96.0, 13.0


def q15(x: float) -> int:
    return max(-32768, min(32767, int(np.floor(x * 32768 + 0.5))))


def carrier(i: int) -> int:
    return i - 864 if i < 864 else i - 863


def filter_row(i: int, span: float, snr_db: float) -> tuple[int, np.ndarray]:
    k = carrier(i)
    mid = int(np.floor((k + 862) / 3 + 0.5))
    first = max(0, min(PLACES - TAPS, mid - TAPS // 2))
    at = 3.0 * (first + np.arange(TAPS)) - 862
    r = np.sinc((at[:, None] - at[None, :]) * span / 2048)
    c = np.linalg.solve(r + np.eye(TAPS) * 10 ** (-snr_db / 10), np.sinc((at - k) * span / 2048))
    return first, c / c.sum()


def rows(span: float, snr_db: float):
    """The rows that differ, and for each carrier its first place and its row"""
    seen, table, use = {}, [], []
    for i in range(TONES):
        first, c = filter_row(i, span, snr_db)
        w = [q15(v) for v in c]
        w[int(np.argmax(np.abs(w)))] += 32768 - sum(w)     # a flat channel comes out as it is
        assert max(map(abs, w)) < 32768
        key = tuple(w)
        if key not in seen:
            seen[key] = len(table)
            table.append(w)
        use.append((first, seen[key]))
    return table, use


def lines(v, per: int) -> str:
    return "\n".join("    " + " ".join(f"{x}," for x in v[i:i + per]) for i in range(0, len(v), per))


def text() -> str:
    circle = np.exp(2j * np.pi * np.arange(1025) / 1024)

    def at(x: float) -> int:
        return int(np.floor(x * 32767 + 0.5))

    table, use = rows(SPAN, SNR_DB)
    out = ["/* Made by dsp/ceva/avatar_tables.py: do not edit.", " *", " * SPDX-License-Identifier: AGPL-3.0-or-later", " */",
           "#ifndef AVATAR_TABLES_H", "#define AVATAR_TABLES_H", "", "#include <stdint.h>", "",
           "/* cos and sin of 2 pi k / 1024, 32767 for 1; one more to go on from the last */",
           "static const int16_t avatar_circle[1025][2] = {", lines([f"{{ {at(z.real)}, {at(z.imag)} }}" for z in circle], 8), "};", "",
           f"/* The channel filter: echoes over {SPAN:g} samples, {SNR_DB:g} dB. Q15, a row's sum is 32768 */",
           f"#define AVATAR_FIR_TAPS {TAPS}", f"#define AVATAR_FIR_ROWS {len(table)}",
           "static const int16_t avatar_fir[AVATAR_FIR_ROWS][AVATAR_FIR_TAPS] = {",
           "\n".join("    { " + ", ".join(map(str, w)) + " }," for w in table), "};",
           "/* A carrier's first place and its row */",
           f"static const uint16_t avatar_fir_first[{TONES}] = {{", lines([f for f, _ in use], 32), "};",
           f"static const uint8_t avatar_fir_row[{TONES}] = {{", lines([r for _, r in use], 48), "};", "", "#endif", ""]
    return "\n".join(out)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--check", action="store_true")
    if not p.parse_args().check:
        OUT.write_text(text())
        return 0
    same = OUT.read_text() == text()
    print("include/avatar_tables.h:", "as made here" if same else "DIFFERS")
    return 0 if same else 1


if __name__ == "__main__":
    sys.exit(main())
