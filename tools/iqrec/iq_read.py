#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Read this and OpenOFDM's IQ recorder `.iqp` streams. Derived from OpenOFDM tools/iq2cs16.py — see ATTRIBUTION.md."""
from __future__ import annotations

import argparse
import json
import os
import re
import struct
import sys

MAGIC = 0x31505149
HDR = struct.Struct("<IHBBHHI")
FMT_IQ88 = 8
FMT_IQ66 = 9
FMT_IQ88_30 = 12
FMT_IQ88_22 = 13
RATES = {
    FMT_IQ88: 27_000_000,
    FMT_IQ66: 27_000_000,
    FMT_IQ88_30: 30_720_000,
    FMT_IQ88_22: 22_400_000,
}


class IqpError(Exception):
    pass


def payload_bytes(fmt: int, n: int) -> int:
    f = fmt & 0x0F
    if f in (FMT_IQ88, FMT_IQ88_30, FMT_IQ88_22):
        return 2 * n
    if f == FMT_IQ66:
        return ((n + 1) // 2) * 3
    raise IqpError(f"frame format {f} is not IQ88/IQ66 (8/9/12/13)")


def unpack_frame(fmt: int, shift: int, n: int, raw: bytes):
    try:
        import numpy as np
    except ImportError as e:
        raise IqpError("numpy required") from e
    f = fmt & 0x0F
    if f in (FMT_IQ88, FMT_IQ88_30, FMT_IQ88_22):
        v = np.frombuffer(raw, dtype=np.int8, count=2 * n).astype(np.int32)
    else:
        b = np.frombuffer(raw, dtype=np.uint8, count=((n + 1) // 2) * 3).astype(np.uint32).reshape(-1, 3)
        w = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
        f6 = np.stack([(w >> 0) & 63, (w >> 6) & 63, (w >> 12) & 63, (w >> 18) & 63], axis=1).astype(np.int32)
        v = np.where(f6 >= 32, f6 - 64, f6).reshape(-1)[: 2 * n]
    if shift >= 1:
        x = (2 * v + 1) << (shift - 1)
    else:
        x = v
    return x.reshape(n, 2)


def parts_of(paths: list[str]) -> list[str]:
    if len(paths) == 1:
        m = re.match(r"^(.*IQ_\d+)\.iqp$", paths[0])
        if m:
            more = []
            k = 2
            while os.path.exists(f"{m.group(1)}_{k}.iqp"):
                more.append(f"{m.group(1)}_{k}.iqp")
                k += 1
            return paths + more
    return list(paths)


def file_rate(paths: list[str]) -> int:
    with open(paths[0], "rb") as fh:
        b = fh.read(HDR.size)
    if len(b) < HDR.size or HDR.unpack(b)[0] != MAGIC:
        raise IqpError(f"{paths[0]}: missing frame header")
    f = HDR.unpack(b)[2] & 0x0F
    if f not in RATES:
        payload_bytes(f, 0)
    return RATES[f]


def iter_frames(paths: list[str]):
    buf = b""
    for p in paths:
        with open(p, "rb") as fh:
            while True:
                more = fh.read(64 << 20)
                if not more:
                    break
                buf += more
                at = 0
                while len(buf) - at >= HDR.size:
                    h = HDR.unpack_from(buf, at)
                    if h[0] != MAGIC:
                        raise IqpError(f"{p}: bad magic at stream offset")
                    plen = payload_bytes(h[2], h[4])
                    if len(buf) - at < HDR.size + plen:
                        break
                    yield h, buf[at + HDR.size : at + HDR.size + plen]
                    at += HDR.size + plen
                buf = buf[at:]
    if buf:
        sys.stderr.write(f"iq_read: {len(buf)} bytes trailing partial frame (ignored)\n")


def convert(
    paths: list[str],
    out: str | None,
    kind: str = "cs16",
    start: float = 0.0,
    seconds: float | None = None,
    cs8_shift: int = 4,
    info: bool = False,
):
    rate = file_rate(paths)
    first = int(round(start * rate))
    last = None if seconds is None else first + int(round(seconds * rate))
    pos = 0
    written = 0
    st = {
        "frames": 0,
        "samples": 0,
        "lost": 0,
        "lost_events": 0,
        "shifts": {},
        "fmt": None,
        "peak_max": 0,
    }
    import numpy as np

    fo = None if info else open(out, "wb")

    def emit(x):
        nonlocal written
        if fo is None or len(x) == 0:
            return
        if kind == "cs16":
            fo.write(x.astype(np.int16).tobytes())
        elif kind == "cs8":
            y = np.clip(x >> cs8_shift, -128, 127).astype(np.int8)
            fo.write(y.tobytes())
        else:
            fo.write((x.astype(np.float32) / 2048.0).tobytes())
        written += len(x)

    def put(x):
        nonlocal pos
        k = len(x)
        a, b = pos, pos + k
        lo = max(a, first)
        hi = b if last is None else min(b, last)
        if hi > lo:
            emit(x[lo - a : hi - a])
        pos = b

    zeros = np.zeros((1 << 16, 2), dtype=np.int32)
    for h, raw in iter_frames(paths):
        _, _, fmt, shift, n, peak, lost = h
        if st["fmt"] is None:
            st["fmt"] = fmt & 0x0F
        elif (fmt & 0x0F) != st["fmt"]:
            raise IqpError(f"format change {st['fmt']} -> {fmt & 0x0F}")
        if st["frames"] and lost:
            st["lost"] += lost
            st["lost_events"] += 1
            left = lost
            while left > 0:
                c = min(left, len(zeros))
                put(zeros[:c])
                left -= c
        put(unpack_frame(fmt, shift, n, raw))
        st["frames"] += 1
        st["samples"] += n
        st["shifts"][shift] = st["shifts"].get(shift, 0) + 1
        st["peak_max"] = max(st["peak_max"], peak)
        if last is not None and pos >= last:
            break
    if fo:
        fo.close()
    st["rate_hz"] = rate
    st["stream_samples"] = pos
    st["written_samples"] = written
    st["seconds"] = pos / rate
    st["files"] = paths
    return st


def main(argv=None):
    ap = argparse.ArgumentParser(description="IQ recorder .iqp → plain samples")
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("-o", "--out")
    ap.add_argument("-f", "--format", default="cs16", choices=["cs16", "cs8", "cf32"])
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--cs8-shift", type=int, default=4)
    ap.add_argument("--info", action="store_true")
    a = ap.parse_args(argv)
    if not a.info and not a.out:
        ap.error("-o or --info required")
    paths = parts_of(a.inputs)
    try:
        st = convert(paths, a.out, a.format, a.start, a.seconds, a.cs8_shift, a.info)
    except IqpError as e:
        sys.stderr.write(f"iq_read: {e}\n")
        return 2
    st["shifts"] = {str(k): v for k, v in sorted(st["shifts"].items())}
    print(json.dumps(st, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())