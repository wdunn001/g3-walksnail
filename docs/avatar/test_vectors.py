#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Tests of the vectors, the models and the checker itself. Needs numpy only: python3 docs/avatar/test_vectors.py"""
import hashlib, json, os, subprocess, sys, tempfile, unittest
from beacon_model import derive, load as load_beacons
from check_decoder import compare, parse

def read(f, mode='r'):
    with open(f, mode) as g:
        return g.read()


HERE = os.path.dirname(os.path.abspath(__file__)); V = os.path.join(HERE, 'vectors'); MAN = json.loads(read(os.path.join(V, 'manifest.json')))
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
        name = MAN['downlink'][0]['name']; exp = os.path.join(V, MAN['downlink'][0]['expected'])
        self.assertEqual(check('cat ' + exp, name).returncode, 0)
        for cmd in ('true', 'false', 'echo nonsense', 'head -n 3 ' + exp, "sed 's/\"video\": \"./\"video\": \"x/' " + exp):
            self.assertEqual(check(cmd, name).returncode, 1, cmd)


class Vectors(unittest.TestCase):
    def test_hashes(self):
        for f, h in MAN['sha256'].items():
            self.assertEqual(hashlib.sha256(read(os.path.join(V, f), 'rb')).hexdigest(), h, f)

    def test_model_reads_all(self):
        r = check(MODEL); self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_beacons(self):
        msgs = read(os.path.join(V, 'beacons.txt')).split(); x = load_beacons(os.path.join(V, 'beacons.cs8')); n = 32
        order = derive(msgs[:n], x[:n]); self.assertTrue(all(len(o) == 1 for o in order))
        with tempfile.TemporaryDirectory() as t:                           # order from the first beacons, applied to the others
            f = os.path.join(t, 'o.json')
            with open(f, 'w') as g:
                json.dump(order, g)
            out = subprocess.run([sys.executable, os.path.join(HERE, 'beacon_model.py'), 'decode', f, os.path.join(V, 'beacons.cs8')], capture_output=True, text=True).stdout
        self.assertEqual([l.split()[0] for l in out.splitlines()], msgs); self.assertEqual(out.count('parity errors 0 '), len(msgs)); self.assertGreater(len(msgs), n)


if __name__ == '__main__':
    unittest.main()
