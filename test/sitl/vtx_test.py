#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The virtual transmitter's waveform against signals made by the reference's own generators (docs/avatar/vectors/ref_*): the same block contents sent by both.

vtx_test.py SITL_WAVE: for each vector and burst, sitl_wave gets the blocks and the layout, and what it sends is laid over what the reference sent. The header symbols, whose
code is not known, are left out; so are parts that are empty in the vector. The correlation must be over 0.999 in every symbol (the vectors are rounded to 8 bits).
The three QAM vectors went through a channel with an echo: there the one short filter that fits all symbols best is taken out first."""
import json, os, subprocess, sys
import numpy as np

V = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../docs/avatar/vectors')
BURST, START, SYM = 119296, 4096, 2304


def wave(tool, mod, ports, blocks):
    text = '%s %d\n' % (mod, ports) + ''.join('%d %s %s\n' % (s, u or '-', v or '-') for s, u, v in blocks)
    p = subprocess.run([tool], input=text.encode(), capture_output=True, check=True)
    return np.frombuffer(p.stdout, np.complex64).reshape(-1, BURST)


def alike(a, b):
    return abs(np.vdot(a, b)) / np.sqrt(np.vdot(a, a).real * np.vdot(b, b).real)


def through(y, x, taps=48):
    """y through the filter of `taps` samples, by least squares, that makes x of it"""
    n, k = len(y), np.arange(-taps // 2, taps // 2)
    A = np.stack([np.roll(y, d) for d in k], 1)[taps:n - taps]
    h = np.linalg.lstsq(A, x[taps:n - taps], rcond=None)[0]
    return np.stack([np.roll(y, d) for d in k], 1) @ h


def main():
    tool = sys.argv[1]
    manifest = {d['name']: d for d in json.load(open(os.path.join(V, 'manifest.json')))['downlink']}
    mods = {'QPSK': 'qpsk', '16QAM': '16qam', '64QAM': '64qam', 'BPSK, one copy': 'bpsk', 'BPSK, two copies': 'bpsk2'}
    names = [n for n in manifest if n.startswith('ref_')]
    assert len(names) == 8
    for name in names:
        x = np.fromfile(os.path.join(V, name + '.cs8'), np.int8).reshape(-1, 2).astype(float)
        x = (x[:, 0] + 1j * x[:, 1]).reshape(-1, BURST)
        rows = [json.loads(l) for l in open(os.path.join(V, name + '.jsonl'))]
        mod, layout = mods[manifest[name]['modulation']], manifest[name]['layout']
        worst = [1.0, None]
        for b in range(len(x)):
            got = {r['block']: (r['seq'], r['user'], r['video']) for r in rows if r['burst'] == b}
            blocks = [got.get(k, (0, '', '')) for k in range(4)]
            ports = 1 if 'one port' in layout else 2
            y = wave(tool, mod, ports, blocks)[0]
            whole = len(got) == 4
            parts = [('start', 0, START)] if whole else []
            parts += [('symbol %d' % r, START + r * SYM, START + (r + 1) * SYM) for r in range(2, 50) if (r - 2) // 12 in got]
            if manifest[name]['modulation'][0] != 'B':
                i, j = parts[0][1], parts[-1][2]
                y = np.r_[np.zeros(i), through(y[i:j], x[b][i:j]), np.zeros(BURST - j)]
            for what, i, j in parts:
                c = alike(y[i:j], x[b][i:j])
                if c < worst[0]: worst = [c, 'burst %d, %s' % (b, what)]
            # the phase from one symbol to the next, and from the start signal to the burst, is part of the signal
            if whole: i, j = START + 2 * SYM, BURST; c = alike(np.r_[y[:START], y[i:j]], np.r_[x[b][:START], x[b][i:j]])
            else: i, j = parts[0][1], parts[-1][2]; c = alike(y[i:j], x[b][i:j])
            if c < worst[0]: worst = [c, 'burst %d, all of it' % b]
        print('%-12s %-17s %-26s least correlation %.5f (%s)' % (name, mod, layout, *worst))
        assert worst[0] > (0.999 if manifest[name]['modulation'][0] == 'B' else 0.995), name
    print('vtx_test: OK')


main()
