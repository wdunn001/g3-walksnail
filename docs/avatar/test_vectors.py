#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Tests of the vectors, the models and the checker itself. Needs numpy only: python3 docs/avatar/test_vectors.py

LIMIT: a pass shows that PROTOCOL.md, the models and the stored signals fit together, and that signals calculated by the reference's generators (ref_*, beacons)
are read by rules written down here. It does not show that any of this fits a real VTX or real goggles: no recording is among the vectors.
The reference decoder runs only if AVATAR_REF="decode_file tables.bin" is set; otherwise that test is reported as skipped."""
import hashlib, json, os, subprocess, sys, tempfile, unittest
from unittest import mock
import numpy as np
import avatar_model as M
import beacon_model as B
from beacon_model import load as load_beacons
from check_decoder import compare, parse

def read(f, mode='r'):
    with open(f, mode) as g:
        return g.read()


HERE = os.path.dirname(os.path.abspath(__file__)); V = os.path.join(HERE, 'vectors'); MAN = json.loads(read(os.path.join(V, 'manifest.json')))
REF = os.environ.get('AVATAR_REF', '').split()
BLOCKS = dict(qpsk_1port=4, qpsk_2port=4, qpsk_2port_both=4, bpsk1_2port_both=4, bpsk2_2port_both=4, ref_qpsk=1, ref_16qam=1, ref_64qam=1, ref_link=4, ref_link2=4, ref_bind=4, ref_bind2=4, ref_video=8,
              **{'16qam_1port': 4, '16qam_2port': 4, '64qam_1port': 4, '64qam_2port': 4})
MODEL = '%s %s decode {iq}' % (sys.executable, os.path.join(HERE, 'avatar_model.py'))


def check(cmd, *args):
    return subprocess.run([sys.executable, os.path.join(HERE, 'check_decoder.py'), '--candidate', cmd, *args], capture_output=True, text=True)


class Checker(unittest.TestCase):
    A = '{"burst":0,"block":0,"ok":true,"seq":1,"user":"aa","video":"bb"}\n'

    def test_compare(self):
        r = parse(self.A)
        self.assertEqual(compare(r, r, True), ([], [], []))
        self.assertTrue(compare(r, parse(self.A.replace('bb', 'bc')), True)[0])
        self.assertTrue(compare(r, parse(self.A.replace('"seq":1', '"seq":2')), True)[0])
        self.assertEqual(compare(r, {}, True)[1], [(0, 0)])
        self.assertTrue(compare({}, r, True)[0]); self.assertEqual(compare({}, r, False)[2], [(0, 0)])
        self.assertEqual(parse(self.A.replace('true', 'false')), {})
        self.assertRaises(ValueError, parse, self.A * 2)

    def test_bad_candidates_fail(self):
        v = MAN['downlink'][0]; name = v['name']; exp = os.path.join(V, v['expected'])
        self.assertEqual(check(MODEL, name).returncode, 0)
        r = check('cat ' + exp, name); self.assertEqual(r.returncode, 1); self.assertIn('CONTROL', r.stdout)      # knows the answer, does not read the signal
        for cmd in ('true', 'false', 'echo nonsense', 'head -n 3 ' + exp, "sed 's/\"video\": \"./\"video\": \"x/' " + exp):
            self.assertEqual(check(cmd, name).returncode, 1, cmd)
        self.assertEqual(check('true', '--allow-missing', '99', name).returncode, 1)
        self.assertNotEqual(check(MODEL, 'no_such_vector').returncode, 0)


class Vectors(unittest.TestCase):
    def test_hashes(self):
        for f, h in MAN['sha256'].items():
            self.assertEqual(hashlib.sha256(read(os.path.join(V, f), 'rb')).hexdigest(), h, f)

    def test_complete(self):
        """nothing can pass because a list is empty"""
        self.assertEqual({v['name']: len(parse(read(os.path.join(V, v['expected'])))) for v in MAN['downlink']}, BLOCKS)
        self.assertEqual({f for f in os.listdir(V)} - {'manifest.json', 'README.md'}, set(MAN['sha256']))

    def test_model_reads_all(self):
        r = check(MODEL); self.assertEqual(r.returncode, 0, r.stdout + r.stderr); self.assertEqual(r.stdout.count('ok  '), len(BLOCKS))

    def test_each_rule_matters(self):
        """One rule changed at a time: signals made by the reference must no longer be readable. So they do test each of these rules.
        Readable means at most 47 corrected bits a block: a wrong odd row can still give the right data, but only by changing 96 parity bits a codeword."""
        def blocks(name):
            n = next(v['bursts'] for v in MAN['downlink'] if v['name'] == name); x = M.load(os.path.join(V, name + '.cs8'))
            return sum(r['ok'] and r['corrected'] < 48 for b in range(n) for r in M.decode_burst(x[b * M.BURST:(b + 1) * M.BURST], '2' if name != 'ref_link' else '1', 8))
        names = ('ref_qpsk', 'ref_16qam', 'ref_64qam', 'ref_link', 'ref_link2')
        for n in names:
            self.assertEqual(blocks(n), BLOCKS[n], n)
        old = M.places
        changes = [('P', np.roll(M.P, 1)), ('A', np.roll(M.A, 1)), ('S', np.roll(M.S, 1)), ('ORDER', np.roll(M.ORDER, 1)), ('ODD', np.roll(M.ODD, 1)), ('ODD', M.ODD & False),
                   ('places', lambda b, c: (old(b, c)[0], 1535 // c - old(b, c)[1], old(b, c)[2]))]
        for key, value in changes:
            for n in names:
                with self.subTest(rule=key, vector=n), mock.patch.object(M, key, value):
                    self.assertEqual(blocks(n), 0)

    def test_beacon_timeline(self):
        """section 11.1: training symbol at 767 and again at 1279, data symbols every 576 samples from 1791"""
        x = load_beacons(os.path.join(V, 'beacons.cs8')); X = np.zeros(512, complex); X[B.K % 512] = B.training(); t = np.fft.ifft(X)
        def corr(a, b):
            return abs(np.vdot(a, b)) / np.linalg.norm(a) / np.linalg.norm(b)
        self.assertEqual((B.TRAIN1, B.TRAIN2, B.DATA, B.DATA + 6 * 576), (767, 1279, 1791, B.LEN)); self.assertEqual(len(x), 40)
        for y in x:
            self.assertFalse(y[:767].any()); self.assertTrue(y[767:].any())
            place = np.array([corr(t, y[s:s + 512]) for s in range(767, B.LEN - 511)]); self.assertEqual(set(767 + np.argsort(place)[-2:]), {767, 1279})
            for s in range(767, 1791, 32):                                # every part of both copies, not only the sum
                self.assertGreater(corr(t[np.arange(s - 767, s - 735) % 512], y[s:s + 32]), .95)
            for s in range(1791, B.LEN, 576):                             # prefix of each data symbol, and none before the prefix
                self.assertGreater(corr(y[s:s + 64], y[s + 512:s + 576]), .99); self.assertLess(corr(y[s - 64:s], y[s + 448:s + 512]), .9)

    def test_beacons(self):
        """order from 32 beacons, applied to the 8 others"""
        msgs = read(os.path.join(V, 'beacons.txt')).split(); x = load_beacons(os.path.join(V, 'beacons.cs8')); n = 32; self.assertEqual((len(msgs), len(x), len(set(msgs))), (40, 40, 40))
        order = B.derive(msgs[:n], x[:n]); self.assertTrue(all(len(o) == 1 for o in order)); self.assertEqual(sorted(o[0] for o in order), sorted(list(range(576)) * 4))
        def held_out():
            with tempfile.TemporaryDirectory() as t:
                f = os.path.join(t, 'o.json'); g = os.path.join(t, 'x.cf32'); x[n:].astype(np.complex64).tofile(g)
                with open(f, 'w') as h:
                    json.dump(order, h)
                return subprocess.run([sys.executable, os.path.join(HERE, 'beacon_model.py'), 'decode', f, g], capture_output=True, text=True).stdout.splitlines()
        out = held_out(); self.assertEqual([l.split()[0] for l in out], msgs[n:]); self.assertTrue(all('parity errors 0 ' in l for l in out))
        order[0], order[1] = order[1], order[0]; order[1152:] = order[1153:] + order[1152:1153]
        self.assertFalse(any('parity errors 0 ' in l for l in held_out()))       # wrong order is noticed
        self.assertFalse(all(len(o) == 1 for o in B.derive(msgs[1:n] + msgs[:1], x[:n])))      # wrong messages give no order
        for key, value in (('A', np.roll(B.A, 1)), ('S', np.roll(B.S, 1)), ('ODD', B.ODD & False)):
            with self.subTest(rule=key), mock.patch.object(B, key, value):
                self.assertFalse(all(len(o) == 1 for o in B.derive(msgs[:n], x[:n])))

    @unittest.skipUnless(REF, 'LIVE REFERENCE NOT RUN: set AVATAR_REF="decode_file tables.bin"')
    def test_live_reference(self):
        r = check(MODEL, '--reference', *REF); self.assertEqual(r.returncode, 0, r.stdout + r.stderr); self.assertEqual(r.stdout.count('ok  '), sum(v['reference_decoder'] for v in MAN['downlink']))


if __name__ == '__main__':
    unittest.main()
