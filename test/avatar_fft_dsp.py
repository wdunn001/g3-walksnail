#!/usr/bin/env python3
"""
avatar_fft_dsp.py: service/avatar_fft.c against the DSP's transform kernels in the simulator, to the bit, at 1024 and 2048 points; and how far both are from the
true transform.

SPDX-License-Identifier: AGPL-3.0-or-later
"""
import ctypes
import dataclasses
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dsp" / "ceva" / "sdk"))
import ceva_asm as ca  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_kernels as kern  # noqa: E402

IN, OUT, SCRATCH, TABLES, CELLS = 0x30000, 0x34000, 0x38000, 0x20000, 0x100


def kernel(n: int):
    """The kernels as the fpvOS mod's program for wide links had them: one halving more than the SDK's, in the first stage"""
    spec = next(s for s in kern.FFT_SPECS if s.n == n)
    spec = dataclasses.replace(spec, s1=(False, True, *spec.s1[2:]))
    # The SDK keeps its tables below its own scratch, which these sizes do not use
    keep, kern.CLEAN_FFT_SCRATCH_A = kern.CLEAN_FFT_SCRATCH_A, IN
    tables = kern.build_fft_tables(base_dmem=TABLES, specs=(spec,))
    kern.CLEAN_FFT_SCRATCH_A = keep
    a = ca.CevaAsm(0x1000)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(8)
    call = a.call_label
    a.call_label = lambda name: call({"sub_r4_stage0_v2_nosc": "sub_r4_stage0_v2_div2"}.get(name, name))
    kern.emit_fourstep_fft_body(a, spec, tables, CELLS, CELLS + 4, CELLS + 8)
    a.call_label = call
    a.nop(8)
    a.halt()
    a.nop(4)
    kern.emit_sub_transpose_vtrans(a)
    kern.emit_sub_r4_stage0_v2(a, True, "sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, True, "sub_r4_stage2_v2_div4")
    kern.emit_sub_fft_stage(a, 2, True, "sub_stage_v2_div2")
    kern.emit_sub_stage_tw2d_v2(a)
    kern.emit_sub_r4_stage0_v4(a, True, "sub_r4_stage0_v4_div2")
    kern.emit_sub_r4_stage2_v4(a, True, "sub_r4_stage2_v4_div4")
    kern.emit_sub_fft_stage(a, 4, True, "sub_stage_v4_div2")
    _, words = a.finalize(align_bytes=32)
    return words, tables


def on_dsp(words, tables, x: np.ndarray) -> tuple[np.ndarray, int]:
    s = ceva_sim.CevaSim(words, base_addr=0x1000, strict_timing=True)
    s.load_bytes(TABLES, tables.blob)
    s.load_bytes(CELLS, struct.pack("<3I", IN, OUT, SCRATCH))
    s.load_bytes(IN, x.astype("<i2").tobytes())
    packets = s.run(start_addr=0x1000, max_packets=60000)
    return np.frombuffer(bytes(s.dump_bytes(OUT, 4 * len(x))), "<i2").reshape(-1, 2), packets


def main() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        so = Path(tmp) / "fft.so"
        subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-I", str(ROOT / "include"), "-o", str(so),
                        str(ROOT / "service" / "avatar_fft.c"), "-lm"], check=True)
        lib = ctypes.CDLL(str(so))
    rng = np.random.default_rng(1)
    for n in (1024, 2048):
        words, tables = kernel(n)
        for name, size in (("quiet", 40), ("usual", 2800), ("loud", 5000), ("full", 0)):
            x = rng.integers(-16384, 16384, (n, 2)) if not size else np.clip(rng.normal(0, size, (n, 2)), -16383, 16383).round().astype(int)
            x = x.astype(np.int16)
            want, packets = on_dsp(words, tables, x)
            got = np.zeros((n, 2), np.int16)
            src = x.copy(order="C")
            lib.avatar_fft(src.ctypes.data_as(ctypes.c_void_p), got.ctypes.data_as(ctypes.c_void_p), n)
            assert np.array_equal(got, want), f"{n} {name}: {np.count_nonzero((got != want).any(axis=1))} of {n} differ"
            true = np.fft.fft(x[:, 0] + 1j * x[:, 1]) * 8 / n
            err = got[:, 0] + 1j * got[:, 1] - true
            print(f"{n} {name}: the same; {packets} packets; error {10 * np.log10(np.mean(abs(err) ** 2) / np.mean(abs(true) ** 2)):.1f} dB, mean {np.mean(err):.2f}")
    print("avatar_fft_dsp: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
