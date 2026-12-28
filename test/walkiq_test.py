#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Recordings from the radio's model to the decoder's checker: walkiq_test.py WALK_RECORD_TEST AVATAR_IQ_FILE

The bursts of docs/avatar/vectors go through the AP firmware, the recorder, tools/walkiq.py and docs/avatar/check_decoder.py."""
import json, os, re, subprocess, sys, tempfile

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'); sys.path.insert(0, os.path.join(ROOT, 'tools')); sys.dont_write_bytecode = True
import walkiq as tool
V = os.path.join(ROOT, 'docs', 'avatar', 'vectors')
RECORDER, DECODER = sys.argv[1:3]
NAMES = ['qpsk_1port', '16qam_1port', '64qam_1port', 'qpsk_2port', '16qam_2port', '64qam_2port', 'ref_link', 'bpsk1_2port_both']
FILES = [os.path.join(V, n + '.cs8') for n in NAMES]
lines = lambda n: [json.loads(x) for x in open(os.path.join(V, n + '.jsonl')) if x.strip()]


def do(*cmd, ok=True, env=None):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, env=dict(os.environ, **(env or {})))
    if ok and r.returncode:
        sys.exit('%s\n%s%s' % (cmd, r.stdout, r.stderr))
    return r


walkiq = lambda *a, **k: do(sys.executable, os.path.join(ROOT, 'tools', 'walkiq.py'), *a, **k)
with tempfile.TemporaryDirectory() as tmp:
    p = lambda n: os.path.join(tmp, n)
    with open(p('want.jsonl'), 'w') as f:                                       # the vectors in the order they are sent, twice
        for b in range(2 * len(NAMES)):
            for r in lines(NAMES[b % len(NAMES)]):
                print(json.dumps(dict(r, burst=b)), file=f)
    for fmt, pick, ant in ((3, 2, 2), (2, 1, 3), (0, 0, 1), (1, 1, 1)):
        wiq = p('f%d.wiq' % fmt); print(do(RECORDER, 'all', fmt, pick, 2 * len(NAMES) + 1, wiq, *FILES).stdout.strip())
        i = walkiq('info', wiq).stdout; assert ', 0 gaps, 0 windows missing' in i and int(re.search(r'(\d+) whole bursts', i)[1]) >= 2 * len(NAMES), i
        print(walkiq('bursts', wiq, p('d%d' % fmt), '--antenna', ant, '--max', 2 * len(NAMES), '--expected', p('want.jsonl')).stdout.strip())
        r = do(sys.executable, os.path.join(ROOT, 'docs', 'avatar', 'check_decoder.py'), '--candidate', DECODER + ' {iq}', '--vectors', p('d%d' % fmt)); print(r.stdout.strip())
        # the same samples to the bit
        x = np.fromfile(p('d%d/f%d.cf32' % (fmt, fmt)), np.complex64).reshape(-1, 119296)
        at = [int(q.split()[1]) for q in open(p('d%d/f%d.txt' % (fmt, fmt))).read().splitlines()[1:]]
        walkiq('raw', wiq, p('raw.cs8'), '--antenna', ant); y = np.fromfile(p('raw.cs8'), np.int8).reshape(-1, 2); v = np.fromfile(FILES[1], np.int8).reshape(-1, 2)
        h = next(tool.Recording(wiq).windows())[0]; near = at[1] - h[14] * tool.WRAP - h[2]
        assert any((y[near + o:near + o + len(v)] == v).all() for o in range(-128, 129)), 'samples changed on the way'
    print(walkiq('info', p('f3.wiq')).stdout.strip())

    # only windows on bursts: the same content, whichever bursts they are
    print(do(RECORDER, 'bursts', 2, 0, 30, p('b.wiq'), *FILES).stdout.strip()); print(walkiq('bursts', p('b.wiq'), p('b')).stdout.strip())
    got = [json.loads(x) for x in do(DECODER, p('b/b.cf32')).stdout.splitlines()]; content = lambda r: (r['seq'], r['user'], r['video'])
    known = {content(r) for n in NAMES for r in lines(n)}
    assert len({r['burst'] for r in got}) >= 24 and all(content(r) in known for r in got), len(got)
    assert os.path.getsize(p('b.wiq')) < 30 * (31 * 4096 * 4 + 128) + 65
    r = do(sys.executable, os.path.join(ROOT, 'docs', 'avatar', 'check_decoder.py'), '--candidate', DECODER + ' {iq}', '--vectors', p('b'), ok=False); assert r.returncode   # nothing to compare with is no pass

    # a lost transfer costs one window, a file that ends early the last one
    do(RECORDER, 'all', 3, 0, 17, p('lost.wiq'), *FILES, env={'LOSE_ONE': '1'}); i = walkiq('info', p('lost.wiq')).stdout; assert ', 1 gaps, 1 windows missing' in i, i
    b = open(p('f3.wiq'), 'rb').read(); open(p('short.wiq'), 'wb').write(b[:len(b) - 1000]); r = walkiq('info', p('short.wiq')); assert 'What is before it is used' in r.stderr and 'whole bursts' in r.stdout
    open(p('bad.wiq'), 'wb').write(b'x' + b[1:]); assert walkiq('info', p('bad.wiq'), ok=False).returncode
    # a full disk ends it with the disk's error
    r = do(RECORDER, 'all', 3, 0, 17, '/dev/full', *FILES, ok=False); assert r.returncode and 'failed 28' in r.stdout, r.stdout + r.stderr
print('walkiq_test: OK')
