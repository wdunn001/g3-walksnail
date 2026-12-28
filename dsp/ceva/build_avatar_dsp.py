#!/usr/bin/env python3
"""
build_avatar_dsp.py: the image for the radio's DSP (assets/avatar_dsp_boot.bin, assets/avatar_dsp.bin): avatar_front.py's programs as jobs, with the DMA for
the ring's samples, the pairs' tables and the decoded words. docs/avatar/DSP.md has the whole picture.

The AP's M7 gives the jobs, one at a time: it writes what a job needs into the DSP's memory and then its number to the mailbox's `op`, which goes back to 0 when
the job is done (dsp/m7/avatar_engine.h). include/avatar_dsp_map.h is made here too and says where everything is.

  build_avatar_dsp.py                simulate every job against the C receiver, then write the files
  build_avatar_dsp.py --check        the same, but only compare with the files there
  build_avatar_dsp.py --check some   a part of it, for test/host-tests.sh
  build_avatar_dsp.py write          write the files without the simulation

SPDX-License-Identifier: AGPL-3.0-or-later
"""
from __future__ import annotations

import ctypes
import json
import math
import struct
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

import avatar_front as af
import avatar_ldpc
import words_kernel as wk
from avatar_front import BITS, FFT, M, MODS, N, RB, ROOT, SYMBOLS, job, loop, pointers, shifts
from words_kernel import ca, fill_const, if_zero, jump, load, store
import ceva_sim
import dsp_container
import dsp_kernels as kern

K = json.loads((ROOT / "contract.json").read_text())["s2dsp"]
BOOT, STAGE, MAGIC, RING, TABLES, BOUNCE = (K[k] for k in ("dsp_image_boot_base", "dsp_image_base", "dsp_magic", "iq_ring_base", "dsp_tables_base", "stream_bounce_base"))
RING_SAMPLES = 89600
PMEM_BASE, ENTRY = 0x2C0, 0x2D0
# The mailbox and what the jobs with a DMA want to know. The other jobs' words are avatar_front.py's JOB
MB_MAGIC, MB_OP, MB_EXT, MB_TO, MB_JOBS = 0x100, 0x104, 0x108, 0x10C, 0x11C
FETCH = 0x140               # two pieces of the ring (address, bytes), the first wanted word's place in WINDOW, how samples lie there
FETCH_BYTES = 8 * FFT + 16  # a DMA begins at a multiple of 16 bytes, two samples
KIND_16, KIND_LOW, KIND_HIGH = 0, 1, 2      # a word is a sample of 16 bits; or its lower or its upper half is one of 8 bits
OPS = ("row", "channel1", "channel2", "soft1", "soft2", "pair", "follow", "start", "respond", "kinds")
OP = {name: 1 + i for i, name in enumerate(OPS)}

# In shared memory: the kinds' addresses for three modulations, then the pairs' tables, one port's and two ports'
TABLE, KINDS = 4608, 4 * N
CELLS_AT = {}
_at = 3 * KINDS
for _ports in (1, 2):
    for _mod in MODS:
        CELLS_AT[_mod, _ports] = _at
        _at += 4 * BITS[_mod] * TABLE
TABLES_BYTES = _at
RESULT = 64 + 64 * wk.OUT_VECS[avatar_ldpc.CODE]       # of a pair
SLOT = 24 * RESULT + 1024                              # of a block: its pairs, and the record behind them
SLOTS = 8
assert TABLES + TABLES_BYTES <= 0x73278000             # what upstream used here, and the radio does not
assert RESULT == 384 and 4 * SLOT <= 0x10000 - 0x4000


# ---- kernels of the image's own; `python3 build_avatar_dsp.py search` finds their orders
@af.kernel(8, "vi7", "vi8", "vi9")
def bytes8(k, per):
    """r0: words with a sample of 8 bits in one half; r1: 16 times that. vi7 = 0xff00, vi8 = 0xff000000, vi9 = 2048; vc0, vc1: to there"""
    for _ in range(per):
        w = k.ld(0)
        k.st(k.mul(k.alu("vxor", k.alu("vand", k.shr(w, 0, "lshift"), "vi7"), k.alu("vand", k.shr(w, 1, "lshift"), "vi8")), "vi9"), 1)


@af.kernel(8)
def fold_first(k, per):
    """r0, r1: samples 1024 apart; r2: a quarter of both. vc0 = -2"""
    for _ in range(per):
        k.st(k.alu("vadd16", k.shr(k.ld(0), 0), k.shr(k.ld(1), 0)), 2)


@af.kernel(8)
def fold_more(k, per):
    """r0: samples, r1: the sum so far; r2"""
    for _ in range(per):
        k.st(k.alu("vadd16", k.shr(k.ld(0), 0), k.ld(1)), 2)


@af.kernel(8)
def back(k, per):
    """r0: bins, r1: the start signal's signs, r2: its tones; r3: them with I and Q changed over. vc0 = 16, vc1 = -16"""
    for _ in range(per):
        v = k.ld(0)
        k.st(k.alu("vand", af.negated(k, k.alu("vxor", k.shr(v, 0, "lshift"), k.shr(v, 1, "lshift")), k.ld(1)), k.ld(2)), 3)


OWN = ("bytes8", "fold_first", "fold_more", "back")
af.HOW.update({
    "bytes8": (47, 4, 2),
    "fold_first": (21, 16, 8),
    "fold_more": (14, 4, 4),
    "back": (43, 60, 3),
})


def emit_sub_take(a: ca.CevaAsm) -> None:
    """2048 samples: every other word from r0 on, to SAMPLES. Upstream's emit_sub_pick_even() (build_fpvos_dsp.py, in the history), from any word on"""
    def ld(v: str, step: str) -> None:
        a.pkt(ca.enc_vlddw(0, v, mode=step, unit=0, vu=0), ca.enc_vlddw(1, v, mode=step, unit=1, vu=1))

    a.label("take")
    a.mov32_d(64, 14)
    a.nop(5)
    a.add(13, 14, 14)
    a.nop(5)
    a.mov_a_to_sc(13, "r0")
    a.mov_a_to_sc(14, "r1")
    a.mov32_r(M.samples, 2)
    a.mov32_r(64, "s0")
    a.mov32_r(128, "s1")
    a.mov32_r(0xFFFFFFA0, "s2")
    a.mov32_r(96, "s3")
    a.mov32_d(8 * FFT // 512 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep("take_end")
    for off in (0, 1):
        ld("vi0", "s1")
        ld("vi1", "s2")
        ld("vi2", "s1")
        ld("vi3", "s3")
        a.nop(1)
        a.vtransdw(0, 1, 2, 3, 0, "vi7", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 2, "vi4", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 4, "vi5", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 6, "vi6", "vi11", off)
    a.nop(2)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 0, "vi8", "vi9", 0)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 2, "vi8", "vi9", 1)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 4, "vi10", "vo0", 0)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 6, "vi10", "vo0", 1)
    a.nop(1)
    a.vstdw("vi8", 2, mode="s0")
    a.vstdw("vi9", 2, mode="s0")
    a.vstdw("vi10", 2, mode="s0")
    a.label("take_end")
    a.vstdw("vo0", 2, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def dma(a: ca.CevaAsm, sub: str, first: int | str, second: int | str, size: int | str) -> None:
    """A DMA and its end. Each value: a number, or "@cell": what is there"""
    for reg, v in enumerate((first, second, size)):
        if isinstance(v, str):
            load(a, int(v[1:]), reg)
        else:
            a.mov32_d(v, reg)
    a.nop(5)
    a.call_label(sub)
    a.nop(4)


def at(cell: int) -> str:
    return f"@{cell}"


def emit_fetch(a: ca.CevaAsm) -> None:
    """FETCH: 2048 samples of one antenna from the ring to SAMPLES"""
    dma(a, "dma_in", at(FETCH), M.window, at(FETCH + 4))
    load(a, FETCH + 12, 2)
    a.nop(1)
    if_zero(a, 2, "fetched_all")
    load(a, FETCH + 4, 5)
    a.mov32_d(M.window, 6)
    a.nop(5)
    a.add(5, 6, 1)
    a.nop(5)
    load(a, FETCH + 8, 0)
    load(a, FETCH + 12, 2)
    a.nop(2)
    a.call_label("dma_in")
    a.nop(4)
    a.label("fetched_all")
    load(a, FETCH + 16, 13)
    a.nop(1)
    a.call_label("take")
    a.nop(4)
    load(a, FETCH + 20, 12)
    a.nop(1)
    if_zero(a, 12, "in_order")
    fill_const(a, 0xFF00, "vi7")
    fill_const(a, 0xFF000000, "vi8")
    fill_const(a, 2048, "vi9")
    a.cmp_eq_imm4(12, KIND_HIGH, pr=0)
    a.nop(3)
    a.br("high_half", cc="pr0")
    a.nop(4)
    shifts(a, vc0=8, vc1=16)
    jump(a, "halves")
    a.label("high_half")
    shifts(a, vc0=-8, vc1=0)
    a.label("halves")
    pointers(a, M.samples, M.samples)
    loop(a, "bytes8", FFT // 16, "bytes8_end")
    a.label("in_order")
    a.nop(1)


def emit_start(a: ca.CevaAsm) -> None:
    """avatar_lock_on(): the start signal's four repeats but for their first and last halves, summed up; then three times back to delays"""
    a.label("start_sum")                            # the first window's two
    shifts(a, vc0=-2)
    pointers(a, M.samples, M.samples + 4096, M.sum)
    loop(a, "fold_first", 64, "fold_first_end")
    jump(a, "done")
    a.label("respond_sum")
    shifts(a, vc0=-2)
    pointers(a, M.samples, M.sum, M.sum)
    loop(a, "fold_more", 64, "fold_more_end")
    af.fft_cells(a, M.sum, M.bins)
    af.fourstep(a, af.SPEC_1024)
    a.mov32_r(M.bins, 0)                            # what is read past the end is the beginning
    a.mov32_r(M.bins + 4096, 1)
    a.nop(3)
    a.vlddw(0, "vi0")
    a.nop(3)
    a.vstdw("vi0", 1)
    a.nop(3)
    for i, to in enumerate(M.cir):
        shifts(a, vc0=16, vc1=-16)
        pointers(a, M.bins + 4 * i, M.start_signs, M.start_tones, M.one)
        loop(a, "back", 64, f"back{i}_end")
        af.fft_cells(a, M.one, to)
        af.fourstep(a, af.SPEC_1024)
    jump(a, "done")


class Named:
    """The labels that are made within get a name of their own in front: the same code may come twice then"""
    def __init__(self, a: ca.CevaAsm, name: str) -> None:
        self.a, self.name = a, name

    def __enter__(self) -> None:
        self.outer, self.first, self.a.labels = self.a.labels, len(self.a._fixups), {}

    def __exit__(self, *_) -> None:
        inner, self.a.labels = self.a.labels, self.outer
        for i in range(self.first, len(self.a._fixups)):
            kind, idx, target, flags = self.a._fixups[i]
            if target in inner:
                self.a._fixups[i] = (kind, idx, self.name + target, flags)
        for name, pc in inner.items():
            assert self.name + name not in self.a.labels
            self.a.labels[self.name + name] = pc


def program() -> tuple[ca.CevaAsm, list[int], bytes]:
    a = ca.CevaAsm(PMEM_BASE)
    a.pad_to(ENTRY)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    a.mov32_d(0, 0)
    a.nop(5)
    for cell in (MB_OP, MB_JOBS):
        store(a, 0, cell)
    a.mov32_d(MAGIC, 0)
    a.nop(5)
    store(a, 0, MB_MAGIC)
    a.label("rest")
    a.nop(2)

    a.label("idle")
    load(a, MB_OP, 1)
    a.nop(1)
    if_zero(a, 1, "idle")
    for name, op in OP.items():
        a.cmp_eq_imm4(1, op, pr=0)
        a.nop(3)
        a.br("op_" + name, cc="pr0")
        a.nop(4)
    jump(a, "done")                                 # no such job

    a.halt = lambda: jump(a, "done")                # where each of the programs is over
    for name in ("row", "start", "respond"):
        a.label("op_" + name)
    emit_fetch(a)

    def turned() -> None:
        load(a, MB_OP, 1)
        a.nop(1)
        for name, to in (("start", "start_sum"), ("respond", "respond_sum")):
            a.cmp_eq_imm4(1, OP[name], pr=0)
            a.nop(3)
            a.br(to, cc="pr0")
            a.nop(4)

    def then_follow() -> None:                      # a row's own job goes on to its pilots, if there are earlier ones
        load(a, job("FOLLOW"), 5)
        a.nop(1)
        if_zero(a, 5, "done")

    over, a.halt = a.halt, then_follow
    af.emit_row(a, turned)
    a.halt = over
    a.label("op_follow")
    af.emit_follow(a)
    emit_start(a)
    for two in (False, True):
        with Named(a, f"ports{1 + two}_"):
            af.emit_channel(a, two)
            af.emit_soft(a, two)
        for op, name in (("channel", "channel"), ("soft", "soft")):
            a.labels[f"op_{op}{1 + two}"] = a.labels[f"ports{1 + two}_{name}"]

    a.label("op_pair")
    dma(a, "dma_in", at(MB_EXT), M.map, TABLE)

    def words_out() -> None:
        for i, cell in enumerate((M.fails, M.tries)):
            load(a, cell, 0)
            a.nop(1)
            store(a, 0, M.result + 4 * i)
        dma(a, "dma_out", M.result, at(MB_TO), RESULT)
        jump(a, "done")
    a.halt = words_out
    af.emit_pair(a)
    a.halt = over

    a.label("op_kinds")
    dma(a, "dma_in", at(MB_EXT), M.kind_at, KINDS)

    a.label("done")
    load(a, MB_JOBS, 1)
    a.nop(1)
    a.add_imm(1, 1, 1)
    a.nop(5)
    store(a, 1, MB_JOBS)
    a.mov32_d(0, 0)
    a.nop(5)
    store(a, 0, MB_OP)
    jump(a, "rest")
    del a.halt

    emit_sub_take(a)
    kern.emit_sub_ddma(a, is_out=False, label="dma_in")
    kern.emit_sub_ddma(a, is_out=True, label="dma_out")
    af.emit_subs(a)
    code, words = a.finalize(align_bytes=32)
    return a, words, code


def start_blobs(c: ctypes.CDLL) -> tuple[bytes, bytes]:
    c.avatar_phy_get.restype = ctypes.POINTER(ctypes.c_int8 * 864)
    signs, tones = np.zeros(1024, np.uint32), np.zeros(1024, np.uint32)
    for n, s in enumerate(c.avatar_phy_get().contents):
        k = (n - 432 if n < 432 else n - 431) % 1024
        signs[k], tones[k] = 0xFFFFFFFF if s < 0 else 0, 0xFFFFFFFF
    return signs.tobytes(), tones.tobytes()


def constants(c: ctypes.CDLL) -> list[tuple[int, bytes]]:
    """What is in the image besides the program. It is the same for all modulations and both layouts"""
    f, sets = af.Front.__new__(af.Front), []
    for mod in MODS:
        for ports in (1, 2):
            f.t = af.Tables()
            c.avatar_front_tables_make(ctypes.byref(f.t), mod, ports)
            sets.append(f.constants())
    assert all(s == sets[0] for s in sets)
    signs, tones = start_blobs(c)
    return [*sets[0], (M.none, bytes(RB)), (M.start_signs, signs), (M.start_tones, tones)]


def build(c: ctypes.CDLL):
    a, words, code = program()
    boot, boot_words = kern.build_clean_bootstrap(boot_addr=BOOT, stage_addr=STAGE, entry_pmem=ENTRY)
    even = lambda b: b + bytes(-len(b) % 64)        # program sections must begin at a multiple of 32 bytes
    pieces = lambda kind, to, b: [(kind, to + o, b[o:o + 4096]) for o in range(0, len(b), 4096)]
    sections = pieces(1, PMEM_BASE, code)
    for to, b in constants(c):
        sections += pieces(2, to, even(b))
    image = dsp_container.pack_container(sections)
    assert len(boot) <= 0x1000 - 64 and STAGE + len(image) <= BOUNCE
    return boot, image, a, words, boot_words


# ---- the header for the AP firmware and the host
def header(image_bytes: int, boot_bytes: int) -> str:
    v: list[tuple[str, int]] = [("MB_MAGIC", MB_MAGIC), ("MB_OP", MB_OP), ("MB_EXT", MB_EXT), ("MB_TO", MB_TO), ("MB_JOBS", MB_JOBS), ("FETCH", FETCH), ("FETCH_BYTES", FETCH_BYTES)]
    v += [(f"OP_{name.upper()}", op) for name, op in OP.items()]
    v += [(f"JOB_{name}", job(name)) for name in af.JOB_AT]
    v += [(f"OUT_{name.upper()}", M.out + 4 * i) for name, i in af.OUT.items()]
    v += [("MOST", M.most), ("FAILS", M.fails), ("TRIES", M.tries), ("CARRIER", M.carrier), ("DELAY", M.delay), ("WINDOW", M.window), ("SIGNS", M.signs), ("COMB9", M.comb[0]),
          ("COMB18", M.comb[1]), ("CHANNEL", M.h[0]), ("CHANNEL_EVERY", M.h[1] - M.h[0]), ("NO_CHANNEL", M.none), ("ROWS", M.rows), ("ROW_BYTES", RB), ("ROWS_KEPT", af.RING),
          ("PLANES", M.planes[0]), ("PLANE_EVERY", M.planes[1] - M.planes[0]), ("RESPONSES", M.cir[0]), ("DMEM_END", M.TOP)]
    v += [("KINDS_BYTES", KINDS), ("TABLE_BYTES", TABLE), ("TABLES_BYTES", TABLES_BYTES), ("PAIR_BYTES", RESULT), ("SLOT_BYTES", SLOT), ("SLOTS", SLOTS)]
    v += [("CELLS_1", CELLS_AT[2, 1]), ("CELLS_2", CELLS_AT[2, 2]), ("IMAGE_BYTES", image_bytes), ("BOOT_BYTES", boot_bytes)]
    assert M.planes[2] - M.planes[1] == M.planes[1] - M.planes[0]
    body = "".join(f"    AD_{k} = {n:#x},\n" for k, n in v)
    border = ", ".join(f"{{ {a}, {b} }}" for a, b in (af.BORDER[m] for m in MODS))
    return f"""/*
 * avatar_dsp_map.h: made by dsp/ceva/build_avatar_dsp.py. Where the DSP's jobs, and what they need, are in its memory (AD_KINDS_BYTES and what follows:
 * in shared memory, from the contract's dsp_tables_base on).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef AVATAR_DSP_MAP_H
#define AVATAR_DSP_MAP_H

enum {{
{body}}};
#define AD_BORDERS {{ {border} }} /* QPSK, 16QAM, 64QAM */

#endif
"""


# ---- the simulator
class Chip(af.Sim):
    """With a DMA that takes the time that upstream measured on the goggles, 2.25 GB/s in and 3.3 out, and leaves nonsense until it is done"""
    until, move, waited = 0, None, 0

    def _exec_packet(self, idx: int, pc: int) -> int:
        if self.move and self.pkt >= self.until:
            src, dst, size = self.move
            self.load_bytes(dst, self.dump_bytes(src, size))
            self.move = None
        status = 1 << 29 if self.move else 0
        self.cpm[0x24] = status
        n = super()._exec_packet(idx, pc)
        self.waited += self.move is not None
        ctl = self.cpm[0x24]
        if ctl != status:
            assert not self.move, f"a DMA at PC {pc:#x} before the last one is done"
            ext, dm, size, out = self.cpm[0x1C], self.cpm[0x20], ctl & 0xFFFFFF, ctl >> 24 == 0x5C
            assert size and ext % 16 == 0 and dm % 16 == 0 and size % 16 == 0 and ext >= 0x73000000 and dm + size <= M.TOP, (hex(ext), hex(dm), size)
            self.move = (dm, ext, size) if out else (ext, dm, size)
            self.until = self.pkt + math.ceil(size * af.RATE / (3300 if out else 2250))
            self.load_bytes(self.move[1], b"\x5A\xA5" * (size // 2))
        return n


class Loader(ceva_sim.CevaSim):
    """The simulator, with both DMAs of the loader"""
    def _exec_packet(self, idx: int, pc: int) -> int:
        n = super()._exec_packet(idx, pc)
        if self.cpm[0x10]:
            assert self.cpm[0x08] % 32 == 0, f"code at {self.cpm[0x08]:#x}: the chip loads it wrongly (upstream)"
            self.pmem[self.cpm[0x0C]] = self.dump_bytes(self.cpm[0x08], self.cpm[0x10])
            self.cpm[0x10] = 0
        if self.cpm[0x24]:
            assert self.cpm[0x24] >> 24 == 0x1C
            self.load_bytes(self.cpm[0x20], self.dump_bytes(self.cpm[0x1C], self.cpm[0x24] & 0xFFFFFF))
            self.cpm[0x24] = 0
        return n


def booted(built) -> Chip:
    """The DSP as the loader leaves it, what its memory had before being noise"""
    boot, image, a, words, boot_words = built
    b = Loader(boot_words, base_addr=BOOT, strict_timing=True, cpm_regs={0x10: 0, 0x24: 0})
    b.pmem = {}
    b.load_bytes(0, np.random.default_rng(7).integers(0, 256, 0x7E000, np.uint8).tobytes())
    b.load_bytes(STAGE, image)
    try:
        b.run(start_addr=BOOT, max_packets=20000)
        raise AssertionError("the loader does not leave")
    except ceva_sim.SimError as e:
        assert f"0x{ENTRY:08x}" in str(e), e
    code = ca.swizzle_128(words, pad_word=0x3CA0)
    assert b"".join(x for _, x in sorted(b.pmem.items())) == code and min(b.pmem) == PMEM_BASE
    s = Chip(words, base_addr=PMEM_BASE, strict_timing=True, cpm_regs={0x24: 0})
    s.mem = b.mem
    s.run(start_addr=ENTRY, stop_at={a.labels["rest"]}, max_packets=1000)
    assert s.read_u32(MB_MAGIC) == MAGIC and s.read_u32(MB_OP) == 0
    return s


def run_op(s: Chip, a: ca.CevaAsm, op: int) -> int:
    """One job through the mailbox; its packets"""
    began, jobs = s.pkt, s.read_u32(MB_JOBS)
    s.write_u32(MB_OP, op)
    s.run(start_addr=a.labels["idle"], stop_at={a.labels["rest"]}, max_packets=s.pkt + 10 ** 6)
    assert s.read_u32(MB_OP) == 0 and s.read_u32(MB_JOBS) == (jobs + 1) & 0xFFFFFFFF and not s.move
    return s.pkt - began


class Board(af.Front):
    """avatar_front.py's comparison with the C receiver, stage by stage, with the image as it is loaded, its mailbox and its DMA. The samples lie in the ring
    with three other antennas' noise around them, some windows over its end."""
    def __init__(self, c, mod: int, two: bool, built, bits: int, antenna: int) -> None:
        self.built, self.bits, self.antenna = built, bits, antenna
        self.place = RING_SAMPLES - 4096 - 3 * af.SYMBOL - 700 - antenna        # of the burst's first sample
        super().__init__(c, mod, two)

    def begin(self) -> None:
        self.a, self.words = self.built[2], len(self.built[3])
        self.s = booted(self.built)
        kinds, self.cells = kinds_and_cells(self)
        self.s.load_bytes(TABLES + (self.mod - 2) * KINDS, kinds)
        self.s.load_bytes(TABLES + CELLS_AT[self.mod, self.per], self.cells)
        self.s.write_u32(MB_EXT, TABLES + (self.mod - 2) * KINDS)
        self.op("kinds")
        self.s.write_u32(M.most, avatar_ldpc.PASSES)

    def op(self, name: str) -> int:
        took = run_op(self.s, self.a, OP[name])
        self.took[name] = self.took.get(name, 0) + took
        return took

    def go(self, *parts: str) -> int:
        own = {"channel": f"channel{self.per}", "soft": f"soft{self.per}"}
        return self.op(own.get(parts[0], parts[0]))

    def put(self, at_: int, window: np.ndarray) -> None:
        rnd = np.random.default_rng(at_ & 0xFFFF)
        iq = window.view(np.int16).reshape(-1, 2)
        n = len(iq) + 2
        first = (at_ + self.place) % RING_SAMPLES
        begin = first & ~1
        if self.bits == 16:
            ring = rnd.integers(-32768, 32768, (n, 4), np.int16)
            ring[first - begin:][:len(iq), 2 * self.antenna:][:, :2] = iq
        else:
            assert not (iq & 15).any()
            ring = rnd.integers(-128, 128, (n, 8), np.int8)
            ring[first - begin:][:len(iq), 2 * self.antenna:][:, :2] = iq >> 4
        raw, one = ring.tobytes(), min(n, RING_SAMPLES - begin) * 8
        self.s.load_bytes(RING + 8 * begin, raw[:one])
        self.s.load_bytes(RING, raw[one:])
        word_ = self.antenna if self.bits == 16 else self.antenna // 2
        kind = KIND_16 if self.bits == 16 else KIND_HIGH if self.antenna & 1 else KIND_LOW
        self.s.load_bytes(FETCH, struct.pack("<6I", RING + 8 * begin, one, RING, len(raw) - one, M.window + 8 * (first - begin) + 4 * word_, kind))
        self.say("FOLLOW", 0)

    def table(self, p: int) -> None:
        self.s.write_u32(MB_EXT, TABLES + CELLS_AT[self.mod, self.per] + p * TABLE)
        self.to = BOUNCE + 0x4000 + p * RESULT
        self.s.write_u32(MB_TO, self.to)

    def pair(self, p: int) -> dict:
        got = super().pair(p)
        out = struct.unpack("<96I", self.s.dump_bytes(self.to, RESULT))
        assert got["data"] == wk.unpack(list(out[16:]), avatar_ldpc.CODE)
        assert got["fails"] == [out[0] & 0xFFFF, out[0] >> 16] and got["passes"] == out[1]
        return got


def kinds_and_cells(f: af.Front) -> tuple[bytes, bytes]:
    return f.kinds(), b"".join(bytes(f.t.cells[p]) for p in range(4 * BITS[f.mod]))


def check_jobs(what: tuple) -> str:
    """A burst, every job's result as the C receiver has it"""
    mod, ports, bits, antenna, pairs = what
    c = af.c_code()
    f = Board(c, mod, ports > 0, build(c), bits, antenna)
    snr = {2: 12, 3: 20, 4: 26}[mod]
    af.made(c, mod, ports, snr, 600, 120, 0.3, 9, 100, 2, 3 + mod + 10 * ports)
    if bits == 8:                                   # the reference gets what the ring can hold
        air = np.ctypeslib.as_array(ctypes.cast(c.avatar_test_air(), ctypes.POINTER(ctypes.c_int16)), (af.BURST, 2))
        air[:] = np.clip(air >> 4, -128, 127) * 16
    code = af.sent(c)
    passes = []

    def done(b: int) -> None:
        for p in range(pairs):
            got = f.pair(p)
            for w in (0, 1):
                assert got["fails"][w] == 0 and got["data"][w] == list(code[b][p + w * 4 * BITS[mod]][:N // 2]), (what, b, p, w, got["fails"])
            passes.append(got["passes"])
    f.burst(done=done)
    share = {k: v for k, v in f.took.items()}
    return f"{MODS[mod]:5} {af.SILENT[ports]:28} ring of {bits:2} bits, antenna {antenna}: every job as in C, {8 * pairs} words as sent, passes {passes}; packets {share}, {f.s.waited} of them for the DMA"


JOBS = [(2, 0, 16, 0, 2), (2, 0, 8, 3, 1), (3, 0, 16, 1, 1), (4, 0, 8, 2, 1), (2, 2, 8, 0, 1), (3, 2, 8, 1, 1), (4, 2, 16, 1, 1), (4, 1, 8, 0, 1)]


def engine_code() -> ctypes.CDLL:
    """The AP's scheduler, a sender and the C receiver"""
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp) / "engine.so"
        subprocess.run(["cc", "-std=c11", "-O2", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"), "-I", str(ROOT / "gen"), "-o", str(lib),
                        *(str(ROOT / "service" / x) for x in (*af.SOURCES, "avatar_dsp.c", "ar8030_ldpc.c")),
                        str(ROOT / "test" / "avatar_sim.c"), str(ROOT / "test" / "avatar_engine_lib.c"), "-lm"], check=True)
        return ctypes.CDLL(str(lib))


PLANNED = ((M.carrier, 384), (M.delay, 384), (FETCH, 24), (job("ROW"), 8), (job("FOLLOW"), 12))     # what the M7 may write while a job that is no row runs
CHIP = 1.42                 # the goggles' packets against the simulator's: docs/avatar/DSP.md
JOB_FN = ctypes.CFUNCTYPE(ctypes.c_double, ctypes.c_uint32, ctypes.c_int64)
SAMPLES_FN = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_int64)


class Radio:
    """The AP's own scheduler with the DSP in the simulator behind it, and a ring that runs on by itself: what a job fetches is what is there at that time"""
    def __init__(self, mod: int, ports: int, bits: int, antenna: int, slow: float) -> None:
        self.c, front = engine_code(), af.c_code()
        self.mod, self.ports, self.bits, self.antenna, self.slow = mod, ports, bits, antenna, slow
        built = build(front)
        self.a, self.s = built[2], booted(built)
        t = af.Front.__new__(af.Front)
        t.t, t.mod = af.Tables(), mod
        front.avatar_front_tables_make(ctypes.byref(t.t), mod, ports)
        kinds, cells = kinds_and_cells(t)
        tables = ctypes.create_string_buffer(TABLES_BYTES)
        assert self.c.avatar_dsp_tables(tables) == 0
        assert tables.raw[(mod - 2) * KINDS:][:KINDS] == kinds and tables.raw[CELLS_AT[mod, ports]:][:len(cells)] == cells
        self.s.load_bytes(TABLES, tables.raw)                   # as the goggles make them
        view = lambda f, n: np.ctypeslib.as_array(ctypes.cast(self.pointer(f), ctypes.POINTER(ctypes.c_uint8)), (n,))
        self.dmem, self.new, self.shared = view("engine_test_dmem", 0x7E000), view("engine_test_new", 0x7E000), view("engine_test_shared", 0x20000)
        self.place, self.x, self.busy, self.jobs = 54321, np.zeros((0, 2), np.int16), 0.0, 0
        self.hooks = JOB_FN(self.job), SAMPLES_FN(self.samples)
        self.c.engine_test_init(self.place, 6, *self.hooks)

    def pointer(self, name: str) -> int:
        f = getattr(self.c, name)
        f.restype = ctypes.c_void_p
        return f()

    def ring(self, index: np.ndarray, now: int) -> np.ndarray:
        """The antenna's samples at these places of the ring, at this time"""
        n = now - 1 - (now - 1 + self.place - index) % RING_SAMPLES
        ok, out = (n >= 0) & (n < len(self.x)), np.zeros((len(index), 2), np.int16)
        out[ok] = self.x[n[ok]]
        return out

    def samples(self, to: int, index: int, n: int, kind: int, word_: int, now: int) -> None:
        assert (kind, word_) == ((0, self.antenna) if self.bits == 16 else (1 + self.antenna % 2, self.antenna // 2))
        assert index % 64 == n % 64 == 0 and index + n <= RING_SAMPLES
        ctypes.memmove(to, self.ring(np.arange(index, index + n), now).tobytes(), 4 * n)

    def fetched(self, now: int) -> None:
        rnd = np.random.default_rng(now)
        for piece in (0, 8):
            at_, size = struct.unpack("<2I", self.s.dump_bytes(FETCH + piece, 8))
            if not size:
                continue
            assert RING <= at_ and at_ + size <= RING + 8 * RING_SAMPLES and at_ % 16 == size % 16 == 0
            v = self.ring(np.arange((at_ - RING) // 8, (at_ - RING + size) // 8), now)
            if self.bits == 16:
                ring = rnd.integers(-32768, 32768, (len(v), 4), np.int16)
            else:
                v, ring = v >> 4, rnd.integers(-128, 128, (len(v), 8), np.int8)
            ring[:, 2 * self.antenna:][:, :2] = v
            self.s.load_bytes(at_, ring.tobytes())

    def job(self, op: int, now: int) -> float:
        s, new = self.s, np.flatnonzero(self.new[::4])
        for i in new:
            if 4 * i not in (MB_OP, MB_JOBS):
                s.load_bytes(int(4 * i), self.dmem[4 * i:4 * i + 4].tobytes())
        self.new[:] = 0
        name, kept = OPS[op - 1], []
        if name in ("row", "start", "respond"):
            self.fetched(now)
        elif name != "follow":
            kept = [s.dump_bytes(at_, n) for at_, n in PLANNED]
            for at_, n in PLANNED:
                s.load_bytes(at_, b"\xEF\xBE\xAD\xDE" * (n // 4))
        took = run_op(s, self.a, op)
        for (at_, n), was in zip(PLANNED, kept):
            assert s.dump_bytes(at_, n) == b"\xEF\xBE\xAD\xDE" * (n // 4), (name, hex(at_))
            s.load_bytes(at_, was)
        for at_, n in ((M.out, 32), (M.fails, 4), (M.tries, 4), *([(M.cir[0], 12288)] if name == "respond" else ())):
            self.dmem[at_:at_ + n] = np.frombuffer(s.dump_bytes(at_, n), np.uint8)
        if name == "pair":
            to = s.read_u32(MB_TO)
            self.shared[to - BOUNCE:to - BOUNCE + RESULT] = np.frombuffer(s.dump_bytes(to, RESULT), np.uint8)
        samples = took * CHIP * self.slow / af.RATE * 22.4
        self.busy += samples
        self.jobs += 1
        return samples


def check_schedule(what: tuple) -> str:
    """Bursts from the ring to corrected words, scheduled by the AP's own code"""
    mod, ports, off, bits, antenna, snr, ppm, slow, bursts, whole = what          # whole: every word must come out right
    r, period, n = Radio(mod, ports, bits, antenna, slow), 160452, 126976
    c, words, said = r.c, 8 * BITS[mod], []
    r.x = np.zeros((bursts * period + n, 2), np.int16)
    data = np.zeros((bursts, 4, 48 * 144), np.uint8)
    windows = []
    for k in range(bursts):
        x = np.zeros((n, 2), np.int16)
        ptr = lambda v: v.ctypes.data_as(ctypes.c_void_p)
        c.engine_test_air(mod, ports, off, ctypes.c_double(snr), ctypes.c_double(3000.0 - 9000 * k), ctypes.c_double(ppm), 5120 + 200 - 300 * k, ctypes.c_uint64(11 + k), ptr(x), n, ptr(data[k]))
        x = np.clip(x, -2048, 2047)
        if bits == 8:
            x = x >> 4 << 4
        at_ = k * period + (-(k * period + r.place)) % 128
        r.x[at_:at_ + n] = x
        windows.append((at_, x))
    dsp = (mod - 1) | (4 | off << 3 if ports == 2 else 0) | antenna << 5
    slot, good, lock, ref = ctypes.c_uint32(), (ctypes.c_uint64 * 4)(), (ctypes.c_int32 * 6)(), np.zeros((4, 48 * 144), np.uint8)
    c.engine_test_burst.restype, c.avatar_dsp_block.restype = ctypes.c_int64, ctypes.c_uint64
    for k, (at_, x) in enumerate(windows):
        r.busy = 0
        until = at_ + period - 2048
        end = c.engine_test_burst(ctypes.c_int64(at_), ctypes.c_int64(until), dsp, int(bits == 16), 13000, k)
        assert end <= until + 300, (what, end - until)
        assert c.engine_test_reference(ptr(x), n, 5120 - 1024, 5120 + 1024, mod, ports, good, ptr(ref), lock) == (off if ports == 2 else 2)
        right = missed = passes = 0
        for b in range(4):
            assert c.engine_test_block(ctypes.byref(slot))
            body = r.shared[slot.value:slot.value + SLOT].tobytes()
            rec = struct.unpack_from("<16I", body, words // 2 * RESULT)
            assert rec[0] == 0x42514957 and rec[1] == k and rec[2] & 0xFFFF == (b | dsp << 8), (what, rec)
            assert list(np.int32(np.uint32(rec[8:12]))) == list(lock)[:4] and rec[12] == lock[4] & 0xFFFF | (lock[5] & 0xFFFF) << 16
            out = np.zeros(48 * 144, np.uint8)
            got = c.avatar_dsp_block(body, words // 2, ctypes.c_uint64(rec[3] | rec[4] << 32), ptr(out))
            assert got == rec[3] | rec[4] << 32
            for w in range(words):
                if got >> w & 1:
                    assert (out[144 * w:][:144] == data[k, b][144 * w:][:144]).all(), (what, k, b, w)
                    right += 1
                elif good[b] >> w & 1:                  # C has it: then there was no time for it, or not for as many passes
                    missed += 1
                    assert not whole, (what, k, b, w, [hex(v) for v in rec])
                assert not got >> w & 1 or rec[5] >> w % (words // 2) & 1
            assert bool(rec[2] >> 16 & 6) == (bin(rec[5]).count("1") < words // 2)
            passes += rec[6]
        assert not c.engine_test_block(ctypes.byref(slot))
        said.append(f"{right} of {4 * words} words, {sum(bin(g).count('1') for g in good)} in C, {missed} of them missing, {passes} passes; DSP busy {100 * r.busy / period:.0f}% of the time, "
                    f"done {np.int32(np.uint32(rec[7])) / 22400:.2f} ms after the burst's end")
        assert not whole or right == 4 * words, (what, said)
    return f"scheduled by the AP's code: {MODS[mod]:5} {ports} port(s), off {off}, {bits} bits, {snr} dB, clock {ppm} ppm off, DSP {slow} times slower than it is: " + "; ".join(said)


SCHEDULES = [(2, 1, 0, 8, 1, 14, 20, 1, 2, True), (3, 1, 0, 16, 0, 20, 20, 1, 1, True), (4, 1, 0, 8, 2, 28, 20, 1, 1, True), (2, 2, 0, 8, 3, 14, 20, 1, 1, True), (3, 2, 2, 8, 0, 20, 20, 1, 1, True),
             (4, 2, 0, 16, 1, 28, 3, 1, 1, True),
             # what there is no time for is left out: a clock so far off that the first block needs four passes; a slower DSP, much slower; a weak signal
             (4, 2, 0, 8, 1, 28, 20, 1, 1, False), (4, 1, 0, 8, 0, 22, 20, 1.6, 2, False), (2, 1, 0, 8, 0, 9, 20, 3, 1, False), (2, 1, 0, 8, 0, 3.5, 20, 1, 1, False)]


def run(work: tuple) -> str:
    return work[0](work[1])


def main() -> int:
    args = sys.argv[1:]
    if args[:1] == ["schedule"]:
        with ProcessPoolExecutor(4) as pool:
            for line in pool.map(check_schedule, [SCHEDULES[int(i)] for i in args[1:]]):
                print(line, flush=True)
        return 0
    if args == ["search"]:
        with ProcessPoolExecutor(4) as pool:
            for name, how in zip(OWN, pool.map(af.best, OWN, [200] * len(OWN))):
                print(f'    "{name}": {how},', flush=True)
        return 0
    check, some = "--check" in args, "some" in args
    c = af.c_code()
    boot, image, a, words, _ = build(c)
    if "write" not in args:
        work = [(check_jobs, j) for j in JOBS] + [(check_schedule, j) for j in SCHEDULES]
        if some:
            work = [(check_jobs, JOBS[0]), (check_jobs, JOBS[4]), (check_schedule, SCHEDULES[0])]
        with ProcessPoolExecutor(4) as pool:
            for line in pool.map(run, work):
                print(line, flush=True)
    wrong = 0
    for path, data in ((ROOT / "assets" / "avatar_dsp_boot.bin", boot), (ROOT / "assets" / "avatar_dsp.bin", image),
                       (ROOT / "include" / "avatar_dsp_map.h", header(len(image), len(boot)).encode())):
        if check:
            same = path.exists() and path.read_bytes() == data
            print(f"{path.name}: {len(data)} bytes, {'as built' if same else 'DIFFERS'}")
            wrong |= not same
        else:
            path.parent.mkdir(exist_ok=True)
            path.write_bytes(data)
            print(f"{path.name}: {len(data)} bytes")
    print(f"program {2 * len(words)} bytes to {PMEM_BASE + 2 * len(words):#x}, tables {TABLES_BYTES} bytes")
    return int(wrong)


if __name__ == "__main__":
    sys.exit(main())
