#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Reads recordings of `walksnail_view record` (docs/walkiq.md).

  walkiq.py info FILE.wiq                      what is in it, gaps, levels, clipping, start signals
  walkiq.py raw FILE.wiq OUT [--antenna N]     one antenna from beginning to end; gaps are zeros. OUT.cs8: 8-bit I, Q, else 32-bit float
  walkiq.py bursts FILE.wiq DIR [--antenna N] [--max N] [--expected FILE.jsonl]
                                               whole bursts, each from its start signal on, and a manifest.json for
                                               docs/avatar/check_decoder.py --vectors DIR"""
import argparse, json, os, struct, sys

import numpy as np

RATE, WRAP, CHUNK, LONGEST = 22400000, 22937600, 4096, 32
BURST, START, LAG = 119296, 4096, 1024
FORMATS = {0: ('quad8', 4, np.int8), 1: ('one16', 1, np.int16), 2: ('pair8', 2, np.int8), 3: ('one8', 1, np.int8)}
_PICK_MAX = (1, 2, 2, 4)  # walk_plan_ok: pick must be below this for each format
HEAD, TAIL, FILE = b'WIQH', b'WIQT', b'WIQF'


def record(f, magic, what):
    """The next 64 bytes as 16 numbers; None at the end of the file"""
    b = f.read(64)
    if not b:
        return None
    if len(b) < 64:
        raise ValueError('%s: the file ends within a record' % what)
    w = struct.unpack('<16I', b); s = 0x5a5a5a5a
    for v in w[:15]:
        s = ((s << 5 | s >> 27) & 0xffffffff) ^ v
    if b[:4] != magic or s != w[15]:
        raise ValueError('%s: not a %s record, or damaged' % (what, magic.decode()))
    return w


class Recording:
    def __init__(self, path):
        self.path = path; self.f = open(path, 'rb')
        w = record(self.f, FILE, path)
        if not w or w[1] != 1 or w[2] != RATE:
            raise ValueError('%s: not a recording this program knows' % path)
        gain = struct.unpack('<i', struct.pack('<I', w[5]))[0]
        self.khz, self.gain, self.follow = w[3], None if gain == 1000 else gain, bool(w[6])
        self.name, self.ants, self.kind = self.format(w[4], path)
        pick = w[4] >> 8 & 0xff
        if pick >= _PICK_MAX[w[4] & 0xff]:
            raise ValueError('%s: antenna choice out of range' % path)
        self.numbers = self.antennas(w[4])

    @staticmethod
    def format(word, what):
        if word & 0xff not in FORMATS:
            raise ValueError('%s: unknown format' % what)
        return FORMATS[word & 0xff]

    @staticmethod
    def antennas(word):
        n, pick = FORMATS[word & 0xff][1], word >> 8 & 0xff
        return [0, 1, 2, 3] if n == 4 else [2 * pick, 2 * pick + 1] if n == 2 else [pick]

    def windows(self):
        """(header, trailer, samples): samples[n, antenna, I or Q]; only chunks that were not written over while they were read"""
        self.f.seek(64)
        n = 0
        while True:
            what = '%s, window %d' % (self.path, n)
            try:
                h = record(self.f, HEAD, what)
                if h is None:
                    return
                t = record(self.f, TAIL, what)
                if t is None:
                    raise ValueError(what + ': the file ends within it')
                _, ants, kind = self.format(h[4], what)
                pick = h[4] >> 8 & 0xff
                if pick >= _PICK_MAX[h[4] & 0xff]:
                    raise ValueError(what + ': antenna choice out of range')
                if self.antennas(h[4]) != self.numbers:
                    raise ValueError(what + ': antenna layout does not match the file header')
                if t[2] > LONGEST or t[3] > t[2]:
                    raise ValueError(what + ': impossible lengths')
                size = t[2] * CHUNK * ants * 2 * np.dtype(kind).itemsize
                b = self.f.read(size); blocks = t[14] & 0xffff                                         # behind the samples: the DSP's words, for `walksnail_view compare`
                if len(b) < size or len(self.f.read(blocks)) < blocks:
                    raise ValueError(what + ': the file ends within it')
            except ValueError as e:
                print('walkiq: %s. What is before it is used.' % e, file=sys.stderr)       # goggles that lose power leave such a file
                return
            yield h, t, np.frombuffer(b, np.dtype(kind).newbyteorder('<')).reshape(-1, ants, 2)[:t[3] * CHUNK]
            n += 1

    def column(self, antenna):
        a = self.numbers[0] if antenna is None else antenna
        if a not in self.numbers:
            sys.exit('antenna %d is not in this recording, only %s' % (a, self.numbers))
        return a, self.numbers.index(a)

    def stretches(self, column):
        """(number of the first sample, complex samples on the 12-bit scale) of all that lies without a gap, in pieces with an overlap of
        one burst, so that each whole burst is in one piece"""
        by = 1 if self.kind is np.int16 else 16
        at, parts, have = 0, [], 0
        for h, _, x in self.windows():
            here = h[14] * WRAP + h[2]; v = (x[:, column, 0] + 1j * x[:, column, 1]).astype(np.complex64) * by
            if parts and here != at + have:
                yield at, np.concatenate(parts); parts, have = [], 0
            if not parts:
                at = here
            parts.append(v); have += len(v)
            if have > 16 * BURST:
                y = np.concatenate(parts); yield at, y
                keep = BURST + 2 * START; parts, at, have = [y[-keep:]], at + have - keep, keep
        if parts:
            yield at, np.concatenate(parts)


def starts(x):
    """Places of start signals: four times the same 1024 samples, so 3072 look like those 1024 on. [(place, metric 0 to 1)]"""
    if len(x) < START + LAG:
        return []
    n = (len(x) - LAG) // 64 * 64
    r = lambda v: np.concatenate([[0], np.cumsum(v.reshape(-1, 64).sum(1))])
    a, b = x[:n].astype(complex), x[LAG:LAG + n].astype(complex); w = 3 * LAG // 64
    c, p, q, ma, mb = r(b * a.conj()), r(abs(a) ** 2), r(abs(b) ** 2), r(a), r(b)
    d = lambda v: v[w:] - v[:-w]
    ab, pa, pb, sa, sb = d(c), d(p), d(q), d(ma), d(mb); m = 3 * LAG
    ab = ab - sb * sa.conj() / m; pa = pa - abs(sa) ** 2 / m; pb = pb - abs(sb) ** 2 / m                     # without the converter's own DC
    metric = np.where((pa > m / 4) & (pb > m / 4), abs(ab) ** 2 / np.maximum(pa * pb, 1e-9), 0)
    out = []
    for i in np.argsort(-metric):
        if metric[i] < 1 / 32:
            break
        if all(abs(i * 64 - at) > BURST // 2 for at, _ in out):
            out.append((int(i) * 64, float(metric[i])))
    return sorted(out)


def bursts(rec, column):
    """(number of the first sample, metric, samples) of each whole burst"""
    last = -BURST
    for at, x in rec.stretches(column):
        for place, metric in starts(x):
            if place + BURST <= len(x) and at + place > last + BURST // 2:
                last = at + place
                yield last, metric, x[place:place + BURST]


def db(p):
    return 10 * np.log10(max(p, 1e-3))


def info(a):
    rec = Recording(a.file); n = samples = gaps = missing = cut = 0; first = last = end = None; power = {k: [] for k in rec.numbers}; full = 0; gains = set(); h = None; seq = None
    top = 2047 if rec.kind is np.int16 else 127
    for h, t, x in rec.windows():
        here = h[14] * WRAP + h[2]
        first = here if first is None else first
        if end is not None and here != end:
            gaps += 1
        if seq is not None:
            missing += (h[1] - seq - 1) & 0xffffffff
        seq = h[1]; end = here + len(x); n += 1; samples += len(x); cut += t[3] < h[3]; gains.add(struct.pack('<I', h[7])); last = t
        if len(x):
            v = x.astype(float) * (1 if rec.kind is np.int16 else 16); full += int((abs(x.astype(int)) >= top).sum())
            for i, k in enumerate(rec.numbers):
                power[k].append((v[:, i] ** 2).sum(1).mean())
    print('%s: %s, antennas %s, 0 Hz is %.3f MHz, gain %s, %s' % (a.file, rec.name, rec.numbers, rec.khz / 1000, 'automatic' if rec.gain is None else '%d dB' % rec.gain, 'windows on bursts' if rec.follow else 'continuous'))
    if not n:
        sys.exit('no windows')
    print('%d windows over %.3f s, %.3f s of samples, %d gaps, %d windows missing by their numbers, %d cut short, %d left out by the radio' % (n, (end - first) / RATE, samples / RATE, gaps, missing, cut, h[12]))
    for k in rec.numbers:
        print('antenna %d: mean power %.1f dB, loudest window %.1f dB (full scale of 12 bits is 69), gain steps seen %s' % (k, db(np.mean(power[k])), db(np.max(power[k])), sorted({g[k] for g in gains})))
    print('values at the converter\'s end: %d of %d; the radio was at most %d samples behind in the last window, its clock and ring disagreed by %d' % (full, 2 * samples * rec.ants, last[4], last[8]))
    for i, k in enumerate(rec.numbers):
        found = [(at, m) for at, m, _ in bursts(rec, i)]; apart = np.diff([at for at, _ in found])
        near = apart[apart < 1.5 * 160452]
        print('antenna %d: %d whole bursts%s' % (k, len(found), ', metric %.2f to %.2f' % (min(m for _, m in found), max(m for _, m in found)) if found else '') +
              (', %.1f samples apart (%.3f us; 7163.055 expected)' % (near.mean(), near.mean() / RATE * 1e6) if len(near) else ''))


def raw(a):
    rec = Recording(a.file); _, c = rec.column(a.antenna); end = None; eight = a.out.endswith('.cs8')
    with open(a.out, 'wb') as f:
        for h, _, x in rec.windows():
            here = h[14] * WRAP + h[2]; v = x[:, c].astype(np.int16) * (1 if rec.kind is np.int16 else 16)
            if end is not None and here > end:
                left = here - end
                while left:                                                          # a gap may be long
                    k = min(left, 1 << 20); np.zeros((k, 2), np.int8 if eight else np.float32).tofile(f); left -= k
            (v >> 4).clip(-128, 127).astype(np.int8).tofile(f) if eight else v.astype(np.float32).tofile(f)
            end = here + len(x)


def cut(a):
    rec = Recording(a.file); number, c = rec.column(a.antenna); os.makedirs(a.dir, exist_ok=True); name = os.path.splitext(os.path.basename(a.file))[0]; n = 0
    with open(os.path.join(a.dir, name + '.cf32'), 'wb') as f, open(os.path.join(a.dir, name + '.txt'), 'w') as t:
        print('burst sample metric power_db', file=t)
        for at, metric, x in bursts(rec, c):
            if a.max and n == a.max:
                break
            x.astype(np.complex64).tofile(f); print(n, at, '%.3f' % metric, '%.1f' % db(np.mean(abs(x) ** 2)), file=t); n += 1
    with open(os.path.join(a.dir, name + '.jsonl'), 'w') as f:
        if a.expected:
            f.write(open(a.expected).read())
    json.dump({'downlink': [{'name': name, 'file': name + '.cf32', 'expected': name + '.jsonl', 'bursts': n, 'modulation': 'not known', 'layout': 'not known', 'signal_from': 'recording %s, antenna %d' % (os.path.basename(a.file), number),
                             'expected_from': a.expected and os.path.basename(a.expected) or 'nothing: use --reference', 'confirmed_by': 'nothing', 'reference_decoder': True, 'clipped_values': 0}]},
              open(os.path.join(a.dir, 'manifest.json'), 'w'), indent=1)
    print('%d whole bursts' % n)
    return 0 if n else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); s = p.add_subparsers(dest='cmd', required=True)
    q = s.add_parser('info'); q.add_argument('file'); q.set_defaults(run=info)
    q = s.add_parser('raw'); q.add_argument('file'); q.add_argument('out'); q.add_argument('--antenna', type=int); q.set_defaults(run=raw)
    q = s.add_parser('bursts'); q.add_argument('file'); q.add_argument('dir'); q.add_argument('--antenna', type=int); q.add_argument('--max', type=int, default=0); q.add_argument('--expected'); q.set_defaults(run=cut)
    a = p.parse_args()
    try:
        return a.run(a)
    except ValueError as e:
        sys.exit('walkiq: %s' % e)


if __name__ == '__main__':
    sys.exit(main())
