#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Host tests for tools/iqrec/iq_read.py (synthetic .iqp vectors)."""
import json
import os
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
IQ_READ = os.path.join(ROOT, "tools", "iqrec", "iq_read.py")
MAGIC = 0x31505149
HDR = struct.Struct("<IHBBHHI")
FMT_IQ88_22 = 13


def _i8(v: int) -> int:
    """Signed int8 as an unsigned byte (Python 3.11+ rejects negative in bytes/bytearray)."""
    v = max(-128, min(127, v))
    return v & 0xFF


def make_frame(seq: int, n: int, shift: int, lost: int, i0: int, q0: int) -> bytes:
    peak = max(abs(i0), abs(q0))
    h = HDR.pack(MAGIC, seq & 0xFFFF, FMT_IQ88_22, shift, n, peak, lost)
    payload = bytearray(2 * n)
    for k in range(n):
        ii = i0 + k
        qq = q0 + k
        payload[2 * k] = _i8(ii)
        payload[2 * k + 1] = _i8(qq)
    return h + bytes(payload)


class TestIqRead(unittest.TestCase):
    def test_rate_and_unpack(self):
        td = tempfile.mkdtemp(prefix="iqp_")
        path = os.path.join(td, "IQ_0001.iqp")
        n = 16
        shift = 4
        raw_i = 40
        with open(path, "wb") as fo:
            fo.write(make_frame(0, n, shift, 0, raw_i, -raw_i))
            fo.write(make_frame(1, n, shift, 100, raw_i, -raw_i))
        proc = subprocess.run(
            [sys.executable, IQ_READ, path, "--info"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        st = json.loads(proc.stdout)
        self.assertEqual(st["rate_hz"], 22_400_000)
        self.assertEqual(st["stream_samples"], 2 * n + 100)
        self.assertEqual(st["lost"], 100)
        self.assertEqual(st["fmt"], FMT_IQ88_22)

        out = os.path.join(td, "out.cs16")
        proc2 = subprocess.run(
            [sys.executable, IQ_READ, path, "-o", out, "-f", "cs16", "--seconds", "0.00001"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc2.returncode, 0, proc2.stderr)
        self.assertTrue(os.path.getsize(out) > 0)

    def test_shift_reconstruction(self):
        from importlib.util import spec_from_loader, module_from_spec
        from importlib.machinery import SourceFileLoader

        spec = spec_from_loader("iq_read", SourceFileLoader("iq_read", IQ_READ))
        mod = module_from_spec(spec)
        spec.loader.exec_module(mod)
        shift = 3
        raw = bytes([_i8(5), _i8(-7)] * 4)
        x = mod.unpack_frame(FMT_IQ88_22, shift, 4, raw)
        self.assertEqual(int(x[0, 0]), (2 * 5 + 1) << (shift - 1))
        self.assertEqual(int(x[0, 1]), (2 * (-7) + 1) << (shift - 1))


if __name__ == "__main__":
    unittest.main()