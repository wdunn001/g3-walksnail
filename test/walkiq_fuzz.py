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


def synthetic_wiq(windows=2, fmt=3, sent=2, pick=0):
    buf = io.BytesIO()
    buf.write(file_header(fmt, pick))
    sb = {0: 8, 1: 4, 2: 4, 3: 2}[fmt]
    for seq in range(windows):
        h = window_rec(HEAD, [seq, seq * 4096, sent, fmt, 1, 5805000, 0, 0, 0, 0, 0, 0, 0, 0])
        t = window_rec(TAIL, [seq, sent, sent, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
        buf.write(h)
        buf.write(t)
        samples = np.zeros(sent * CHUNK * sb, np.int8)
        buf.write(samples.tobytes())
    return buf.getvalue()


def reseal_file_header(data, mutate):
    if len(data) < 64:
        return data
    data = bytearray(data)
    w = list(struct.unpack('<16I', data[:64]))
    mutate(w)
    data[:64] = seal(w)
    return data


class Hits:
    def __init__(self):
        self.bad_magic = 0
        self.bad_version = 0
        self.trunc = 0
        self.bad_window = 0
        self.partial_used = 0
        self.window_ok = 0
        self.info_ok = 0
        self.bad_pick = 0


def run_path(path, hits):
    try:
        rec = tool.Recording(path)
    except ValueError as e:
        msg = str(e)
        if 'antenna choice out of range' in msg:
            hits.bad_pick += 1
        elif 'not a' in msg and 'WIQF' in msg:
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
    assert 'Traceback' not in (r.stderr + r.stdout), 'walkiq info crashed:\n' + r.stderr + r.stdout
    if r.returncode == 0:
        hits.info_ok += 1
    elif 'What is before it is used' in r.stderr:
        hits.partial_used += 1


def regression_trunc_file(hits, good):
    with tempfile.NamedTemporaryFile(suffix='.wiq', delete=False) as f:
        f.write(good[:48])
        path = f.name
    try:
        run_path(path, hits)
    finally:
        os.unlink(path)


def regression_bad_pick(hits):
    data = bytearray(synthetic_wiq(1, fmt=3, sent=2, pick=0))
    data = reseal_file_header(data, lambda w: w.__setitem__(4, 3 | 4 << 8))
    with tempfile.NamedTemporaryFile(suffix='.wiq', delete=False) as f:
        f.write(data)
        path = f.name
    try:
        run_path(path, hits)
        classify_info(path, hits)
    finally:
        os.unlink(path)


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
        regression_trunc_file(hits, good)
        regression_bad_pick(hits)

        seeds = [0xA5A5A5A5, 0xDEADBEEF, 0xC0FFEE00]
        for seed in seeds:
            g = rnd(seed)
            for _ in range(400):
                fmt = next(g) % 4
                data = bytearray(good if next(g) % 5 else synthetic_wiq(1 + next(g) % 4, fmt, 1 + next(g) % 8, next(g) % 8))
                if next(g) % 4 == 0:
                    pick = next(g) % 8
                    data = reseal_file_header(data, lambda w, pick=pick: w.__setitem__(4, (w[4] & 0xff) | pick << 8))
                if next(g) % 5 == 0:
                    bad_fmt = 4 + next(g) % 8
                    data = reseal_file_header(data, lambda w, bad_fmt=bad_fmt: w.__setitem__(4, bad_fmt | (w[4] & 0xffffff00)))
                if next(g) % 6 == 0 and len(data) >= 128:
                    wh = list(struct.unpack('<16I', data[64:128]))
                    wh[2] = (wh[2] + next(g) * 8192) % tool.WRAP
                    wh[3] = 1 + next(g) % 40
                    data[64:128] = seal(wh)
                n = next(g) % (len(data) + 1)
                data = data[:n]
                for _ in range(next(g) % 32):
                    if not data:
                        break
                    if next(g) % 4 == 0 and len(data) >= 64:
                        data[next(g) % 64] ^= 1 << (next(g) % 8)
                        data = reseal_file_header(data, lambda w: None)
                        continue
                    data[next(g) % len(data)] ^= 1 << (next(g) % 8)
                path = os.path.join(tmp, 'f%d.bin' % next(g))
                open(path, 'wb').write(data)
                run_path(path, hits)
                if next(g) % 3 == 0:
                    classify_info(path, hits)

    need = ('bad_magic', 'trunc', 'window_ok', 'info_ok', 'bad_pick')
    for name in need:
        assert getattr(hits, name), 'walkiq_fuzz never hit %s' % name
    print('walkiq_fuzz: ok: bad_magic=%d trunc=%d partial=%d window_ok=%d info_ok=%d bad_pick=%d' %
          (hits.bad_magic, hits.trunc, hits.partial_used, hits.window_ok, hits.info_ok, hits.bad_pick))
    return 0


if __name__ == '__main__':
    sys.exit(main())