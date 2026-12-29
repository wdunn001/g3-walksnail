#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Deterministic fuzz of tools/walkiq.py on synthetic and corrupted .wiq files. walkiq_fuzz.py"""
import io
import os
import struct
import sys
import tempfile

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import walkiq as tool

RATE, CHUNK = 22400000, 4096
FILE, HEAD, TAIL = b'WIQF', b'WIQH', b'WIQT'


def seal(words):
    s = 0x5A5A5A5A
    for v in words[:15]:
        s = ((s << 5 | s >> 27) & 0xFFFFFFFF) ^ v
    words[15] = s
    return struct.pack('<16I', *words)


def file_header(fmt=3, pick=0):
    w = [struct.unpack('<I', FILE)[0], 1, RATE, 5805000, fmt | pick << 8, 1000, 0, CHUNK] + [0] * 8
    return seal(w)


def window_rec(magic, body):
    w = [struct.unpack('<I', magic)[0]] + list(body) + [0] * (15 - len(body))
    return seal(w)


def synthetic_wiq(windows=2, fmt=3, sent=2):
    buf = io.BytesIO()
    buf.write(file_header(fmt, 0))
    sb = {0: 8, 1: 4, 2: 4, 3: 2}[fmt]
    for seq in range(windows):
        h = window_rec(HEAD, [seq, seq * 4096, sent, fmt, 1, 5805000, 0, 0, 0, 0, 0, 0, 0, 0])
        t = window_rec(TAIL, [seq, sent, sent, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
        buf.write(h)
        buf.write(t)
        samples = np.zeros(sent * CHUNK * sb, np.int8)
        buf.write(samples.tobytes())
    return buf.getvalue()


class Hits:
    def __init__(self):
        self.bad_magic = 0
        self.bad_version = 0
        self.trunc = 0
        self.bad_window = 0
        self.partial_used = 0
        self.window_ok = 0
        self.info_ok = 0


def run_path(path, hits):
    try:
        rec = tool.Recording(path)
    except ValueError as e:
        msg = str(e)
        if 'not a' in msg and 'WIQF' in msg:
            hits.bad_magic += 1
        elif 'not a recording' in msg:
            hits.bad_version += 1
        elif 'ends within' in msg:
            hits.trunc += 1
        else:
            hits.bad_window += 1
        return
    for h, t, x in rec.windows():
        hits.window_ok += 1
        _ = h, t, x
    with open(path, 'rb') as f:
        tail = f.read()
    if len(tail) < 64:
        hits.trunc += 1


def classify_info(path, hits):
    import subprocess
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'walkiq.py'), 'info', path], capture_output=True, text=True)
    if r.returncode == 0:
        hits.info_ok += 1
    elif 'What is before it is used' in r.stderr:
        hits.partial_used += 1


def rnd(seed):
    s = seed & 0xFFFFFFFF
    while True:
        s = (s * 1664525 + 1013904223) & 0xFFFFFFFF
        yield s >> 16


def main():
    hits = Hits()
    good = synthetic_wiq()
    with tempfile.TemporaryDirectory() as tmp:
        base = os.path.join(tmp, 'base.wiq')
        open(base, 'wb').write(good)
        run_path(base, hits)
        classify_info(base, hits)

        seeds = [0xA5A5A5A5, 0xDEADBEEF, 0xC0FFEE00]
        r = rnd(1)
        for seed in seeds:
            g = rnd(seed)
            for _ in range(400):
                data = bytearray(good if next(g) % 5 else synthetic_wiq(1 + next(g) % 4, next(g) % 4, 1 + next(g) % 8))
                n = next(g) % (len(data) + 1)
                data = data[:n]
                for _ in range(next(g) % 32):
                    if not data:
                        break
                    data[next(g) % len(data)] ^= 1 << (next(g) % 8)
                path = os.path.join(tmp, 'f%d.bin' % next(g))
                open(path, 'wb').write(data)
                run_path(path, hits)
                if next(g) % 3 == 0:
                    classify_info(path, hits)

    need = ('bad_magic', 'trunc', 'window_ok', 'info_ok')
    for name in need:
        assert getattr(hits, name), 'walkiq_fuzz never hit %s' % name
    print('walkiq_fuzz: ok: bad_magic=%d trunc=%d partial=%d window_ok=%d info_ok=%d' %
          (hits.bad_magic, hits.trunc, hits.partial_used, hits.window_ok, hits.info_ok))
    return 0


if __name__ == '__main__':
    sys.exit(main())