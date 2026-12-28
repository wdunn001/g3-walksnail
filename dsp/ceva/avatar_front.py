#!/usr/bin/env python3
"""
The Walksnail Avatar's front end on the CEVA-XC4500: from a symbol's samples to the soft values that avatar_ldpc.py's decoder takes. It is stages 3 to 7 of the
reference receiver, service/avatar_rx.c, bit for bit, with one antenna and soft values of 8 bits (`limit` 127). docs/avatar/DSP.md has the formats, the memory
and the times.

Five programs, each over when it gets to its last label. The host does the angles (service/avatar_fft.c) and says where things are (class Host):

  row       avatar_row(): the window at SAMPLES brought to size, its offset taken off, turned by the carrier; the SDK's transform; the carriers in ascending
            order, turned by the delay, the signs taken off
  follow    avatar_follow_sums(): the pilots against those 3 (6) symbols before
  channel   avatar_channel(): the pilots of 9 (3) symbols on one grid, held on their neighbours, through the filter of 13 taps; the ends apart. Then
            avatar_phase_sum() for one symbol or two
  soft      avatar_equalise() with the phase from the host, avatar_word_soft()'s arithmetic, and into the block's planes
  pair      its order: code words p and p + half a block. The table at MAP, the cells' addresses, their words, the two in order, and the decoder

  avatar_front.py              the check, against the C code; `some`: a part of it
  avatar_front.py cost         packets, and memory
  avatar_front.py search       the kernels' orders (HOW)

SPDX-License-Identifier: AGPL-3.0-or-later
"""
from __future__ import annotations

import ctypes
import dataclasses
import json
import pathlib
import struct
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import avatar_ldpc
import words_kernel as wk
from words_kernel import ROOT, ca, fill, fill_const, if_negative, if_zero, jump, ldpc, load, repeat, store
import ceva_sim
import dsp_kernels as kern

FFT, CP, SYMBOL, SYMBOLS, HEADER, BLOCK, HALF = 2048, 256, 2304, 50, 2, 12, 6
MID, TONES, ROW = 864, 1728, 1760
VECS = ROW // 16
RB = 4 * ROW                                # bytes of a row
RING = 24                                   # rows that are kept: a block's and those before and after that its channel is from, two ports
MODS = {2: "QPSK", 3: "16QAM", 4: "64QAM"}  # avatar_mod
BITS = {2: 2, 3: 4, 4: 6}
BORDER = {2: (0, 0), 3: (6908, 0), 4: (6742, 3371)}
LIMIT, N, FULL = 127, 2304, 16383
TAPS, TAP_VECS, EDGE_TAPS = 13, 3, 17
LOW, HIGH = 2, 3                            # the outermost vectors, which have weights of their own
INNER = 108                                 # vectors that the filter goes over: all but the last ones, which HIGH comes over
RATE = 832                                  # packets a microsecond
BURST = 4096 + SYMBOLS * SYMBOL              # samples, with the start signal
BURST_US, SYMBOL_US = 7163.055, SYMBOL / 22.4
# The SDK's transform with the first stage halving too: test/avatar_fft_dsp.py, avatar_fft()
SPEC, SPEC_1024 = (dataclasses.replace(s, s1=(False, True, *s.s1[2:])) for s in (kern.FFT_SPECS[-1], kern.FFT_SPECS[-2]))


class Memory:
    """DMEM. What lasts for a burst first; then the rows; then what a symbol needs, and in the same place what a pair needs: a block's symbols are all done before
    its first pair; then the planes, the last ones only used at 64QAM."""
    TOP = 0x7D000

    def __init__(self) -> None:
        self.at = 0x1C0
        self.parts: list[tuple[str, str, int, int]] = []
        cell = lambda name: self.take("cells", name, 4, 4)
        self.fails, self.tries, self.most, self.fft_arg, self.fft_out, self.fft_scr = map(cell, ("FAILS", "TRIES", "MOST", "FFT_ARG", "FFT_OUT", "FFT_SCR"))
        keep = lambda name, size: self.take("burst", name, size, 64)
        self.job = keep("JOB", 384)          # what the host says
        self.out = keep("OUT", 64)           # and is told: follow's sums, the phases' sums
        self.carrier, self.delay = keep("CARRIER", 4 * 96), keep("DELAY", 4 * 96)       # avatar_turns
        self.signs = keep("SIGNS", 4 * (ROW + 32))
        self.comb = [keep("COMB9", 4 * (ROW + 32)), keep("COMB18", 4 * (ROW + 32))]
        self.tap = keep("TAP", 4 * 48 * TAPS)
        self.low, self.high = keep("LOW", 64 * LOW * EDGE_TAPS), keep("HIGH", 64 * HIGH * EDGE_TAPS)
        self.fft_tables = kern.build_fft_tables(base_dmem=(self.at + 63) & ~63, specs=(SPEC, SPEC_1024))
        assert keep("FFT_TABLES", len(self.fft_tables.blob)) == self.fft_tables.base_dmem
        self.kind_at = keep("KIND_AT", 4 * N)
        self.code = ldpc.base_matrices()[avatar_ldpc.CODE]
        size = 4 * len(ldpc.tables(self.code, 0x10000)[0])
        self.decode = keep("DECODER_LIST", size)
        self.tables = {avatar_ldpc.CODE: self.decode}
        self.h = [keep(f"CHANNEL_{i}", 2 * RB) for i in range(2)]       # one is made while the other is used
        self.none = keep("NO_CHANNEL", RB)
        self.start_signs, self.start_tones = keep("START_SIGNS", 4096), keep("START_TONES", 4096)       # by bin: all ones where it is -1; where there is one
        begin = self.at = (self.at + 63) & ~63
        self.place = ldpc.Place(begin, begin + 24 * ldpc.COL)
        self.code_blob = struct.pack(f"<{size // 4}I", *ldpc.tables(self.code, begin)[0])
        pair = lambda name, size: self.take("pair", name, size, 64)
        pair("DECODER", self.place.end - begin)
        self.map = pair("MAP", 2 * 4608)     # two: the next one comes while one is at work
        self.addr = pair("ADDR", 4 * N + 128)
        self.raw = pair("RAW", 4 * N + 128) + 64
        self.result = pair("RESULT", 64 + 64 * wk.OUT_VECS[avatar_ldpc.CODE])
        pair_end, self.at = self.at, begin
        sym = lambda name, size: self.take("symbol", name, size, 64)
        self.samples = sym("SAMPLES", 4 * FFT)
        self.scratch = sym("FFT_SCRATCH", 4 * FFT)
        self.bins = sym("BINS", 4 * FFT + 128)
        self.turns = sym("TURNS", 4 * FFT)
        self.splat = sym("SPLAT", 64 * 32)
        self.grid = sym("GRID", RB + 128) + 64
        self.held = sym("HELD", RB + 256) + 128
        self.acc = sym("SUMS", 64 * 32)
        self.z, self.gain = sym("Z", 2 * RB), sym("GAIN", RB)
        self.v = [sym(f"V{i}", RB) for i in range(3)]
        self.at = max(self.at, pair_end)
        self.rows = self.take("rows", "ROWS", RING * RB, 64)
        # In the place of others: a symbol's samples of all antennas as the ring has them, where the channel's use of it is over; and the start signal's sum and
        # its three impulse responses, where the rows of the burst before were
        self.window = self.z
        assert self.window + 16400 <= self.v[0]
        self.sum, self.one, *self.cir = (self.rows + 4096 * i for i in range(5))
        self.planes = [self.take("planes", f"KIND_{i}", HALF * RB, 64) for i in range(3)]
        assert self.at <= self.TOP, hex(self.at)

    def take(self, kind: str, name: str, size: int, align: int) -> int:
        at = (self.at + align - 1) // align * align
        self.at = at + size
        self.parts.append((kind, name, at, size))
        return at


M = Memory()


def pilot_first(two: bool, r: int) -> int:
    """docs/avatar/PROTOCOL.md, 4.1; K = -864 is a multiple of 9"""
    return (8 + 3 * (r // 2)) % 9 if two else (8 + 6 * r) % 9


def port_first(r: int, port: int) -> int:
    """4.3: port 0 has the pilots on odd K in even symbols, and the others in odd ones; the other way round where r // 2 mod 3 = 2"""
    first, even = pilot_first(True, r), (r // 2 % 3 == 2) ^ (r & 1) ^ port
    return first + 9 if first % 2 == even else first


def comb(first: int, every: int) -> int:
    """A row that is all ones at the places first + every * n"""
    return M.comb[every == 18] + 4 * (-first % every)


# ---- the kernels: what a pass of a loop does. HOW: packets a pass, and search()'s order for that
HOW: dict[str, tuple[int, int, int]] = {
    "size_up": (63, 149, 7),
    "size_down": (45, 146, 5),
    "turns": (15, 0, 1),
    "turned": (18, 3, 1),
    "tones": (22, 12, 1),
    "against": (110, 1, 2),
    "phase_one": (93, 145, 3),
    "phase_two": (113, 85, 3),
    "total6": (13, 0, 1),
    "total12": (22, 28, 1),
    "grid_first": (28, 24, 1),
    "grid_more": (36, 12, 1),
    "hold": (24, 11, 1),
    "taps_first": (45, 25, 4),
    "taps_more": (27, 136, 1),
    "taps_last": (34, 39, 3),
    "equal_one": (50, 34, 6),
    "equal_two": (78, 0, 7),
    "soft1": (35, 0, 1),
    "soft2": (49, 51, 6),
    "soft3": (97, 137, 6),
    "plane_first": (12, 0, 1),
    "plane_second": (32, 0, 4),
    "cells": (26, 0, 3),
    "pick": (40, 5, 1),
}
KERNELS: dict[str, tuple] = {}


def k_run(k: ldpc.Sched, a: ca.CevaAsm | None, seed: int, keep: int) -> int:
    ops = list(k.ops)                   # run() turns operands round in it
    try:
        return k.run(a or ca.CevaAsm(0), seed, keep)
    finally:
        k.ops = ops


def kernel(per: int, *used: str):
    """`per` vectors a pass; `used`: registers with constants in them"""
    def wrap(f):
        KERNELS[f.__name__] = (f, per, used)
        return f
    return wrap


def sched(name: str, end: str | None) -> ldpc.Sched:
    f, per, used = KERNELS[name]
    k = ldpc.Sched([r for r in wk.REGS if r not in used])
    k.beside, k.end = True, end
    f(k, per)
    return k


def best(name: str, tries: int) -> tuple[int, int, int]:
    """(packets, seed, keep)"""
    found = []
    for keep in range(1, 9):
        for seed in range(tries):
            try:
                found.append((k_run(sched(name, None), None, seed, keep), seed, keep))
            except ldpc.NoRegister:
                pass
    if not found:
        raise SystemExit(f"{name}: too few registers")
    return min(found)


def order(name: str) -> tuple[int, int]:
    if name not in HOW:                     # a new kernel, until search() has been at it
        HOW[name] = best(name, 4)
    n, *how = HOW[name]
    assert k_run(sched(name, None), None, *how) == n, f"{name} has changed: search"
    return tuple(how)


def loop(a: ca.CevaAsm, name: str, n: int, label: str) -> None:
    """n vectors through a kernel. The pointers and constants are set. Uses a1"""
    per = KERNELS[name][1]
    assert n % per == 0 and n // per > 1, (name, n, per)
    how = order(name)
    a.mov32_r(64, "s0")
    repeat(a, n // per, label)
    begin = a.pc
    k_run(sched(name, label), a, *how)
    assert a.pc - begin >= 16, name         # the goggles run a shorter body once only (upstream's build_fpvos_burst.py, in the history)
    a.nop(2)


def once(a: ca.CevaAsm, name: str) -> None:
    how = order(name)
    a.mov32_r(64, "s0")
    a.nop(3)
    k_run(sched(name, None), a, *how)
    a.nop(4)


def tree(k: ldpc.Sched, op: str, v: list[int]) -> int:
    v = list(v)
    while len(v) > 1:
        v.append(k.alu(op, v.pop(0), v.pop(0)))
    return v[0]


def negated(k, x, mask):
    """x with the halves turned over where the mask is all ones"""
    return k.alu("vsub16", k.alu("vxor", x, mask), mask)


def clip(k, x, low, high):
    """`low` and `high`: registers with the least and the largest value"""
    return k.alu("vmax16", k.alu("vmin16", x, high), low)


# -- samples and tones
SIZE = ("vi4", "vi5", "vi6", "vi7", "vi8")          # the least and the largest before the shift, and after it; the offset


@kernel(8, *SIZE)
def size_up(k, per):
    """r0: samples; r1: times 2^vc0, no larger than FULL, less the offset, and that no larger: sample() in C"""
    for _ in range(per):
        x = clip(k, k.shr(clip(k, k.ld(0), "vi4", "vi5"), 0, "lshiftw"), "vi6", "vi7")
        k.st(clip(k, k.alu("vsub16", x, "vi8"), "vi6", "vi7"), 1)


@kernel(8, *SIZE)
def size_down(k, per):
    for _ in range(per):
        x = clip(k, k.shr(k.ld(0), 0), "vi6", "vi7")
        k.st(clip(k, k.alu("vsub16", x, "vi8"), "vi6", "vi7"), 1)


@kernel(8, "vi8", "vi9", "vi10", "vi11")
def turns(k, per):
    """r0: every 64th turn, a vector each; r1: all. vi8 to vi11: the 64 fine ones"""
    for _ in range(per // 4):
        c = k.ld(0)
        for fine in range(4):
            k.st(k.mul(c, f"vi{8 + fine}", conj=False), 1)


@kernel(8)
def turned(k, per):
    """r0 times the conjugate of r1; r2"""
    for _ in range(per):
        k.st(k.mul(k.ld(0), k.ld(1)), 2)


@kernel(8)
def tones(k, per):
    """r0: bins, r1: turns, r2: signs; r3"""
    for _ in range(per):
        k.st(negated(k, k.mul(k.ld(0), k.ld(1)), k.ld(2)), 3)


# -- sums over the pilots. vc0 = 3, vc1 = 16, vc2 = -16
def _add_up(k, products, re, im) -> None:
    """One after the other: a tree wants more registers than there are"""
    for halves, to in (([k.shr(k.shr(u, 1, "lshift"), 2, "ashift") for u in products], re), ([k.shr(u, 2, "ashift") for u in products], im)):
        v = halves[0]
        for x in halves[1:]:
            v = k.alu("vadd32", v, x)
        k.st(v, to)


def _times8(k, x):
    return k.shr(clip(k, x, "vi6", "vi7"), 0, "lshiftw")


@kernel(9, "vi6", "vi7")
def against(k, per):
    """r0: a row, r1: an earlier one, r2: comb; r3, r5: 9 vectors' sums of one along the other, I and Q. vi6, vi7 = -4095, 4095"""
    _add_up(k, [k.mul(_times8(k, k.alu("vand", k.ld(0), k.ld(2))), _times8(k, k.ld(1))) for _ in range(per)], 3, 5)


@kernel(9, "vi6", "vi7", "vi11", "vo3")
def phase_one(k, per):
    """r0: a row, r1: the channel, r2: comb; r3, r5. vi11 = 32767, vo3 = 0"""
    _add_up(k, [k.mul(_times8(k, k.alu("vsub16", "vo3", k.ld(0))), k.mul(k.alu("vand", k.ld(1), k.ld(2)), "vi11")) for _ in range(per)], 3, 5)


@kernel(9, "vi6", "vi7", "vi11", "vo3")
def phase_two(k, per):
    """r0: a row; r1, r2: port 0's channel and comb; r6, r7: port 1's; r3, r5"""
    _add_up(k, [k.mul(_times8(k, k.alu("vsub16", "vo3", k.ld(0))),
                      k.mul(k.alu("vxor", k.alu("vand", k.ld(1), k.ld(2)), k.alu("vand", k.ld(6), k.ld(7))), "vi11")) for _ in range(per)], 3, 5)


@kernel(6)
def total6(k, per):
    """r0; r1"""
    k.st(tree(k, "vadd32", [k.ld(0) for _ in range(per)]), 1)


@kernel(12)
def total12(k, per):
    k.st(tree(k, "vadd32", [k.ld(0) for _ in range(per)]), 1)


# -- the channel
@kernel(10)
def grid_first(k, per):
    """r0, r1, r2: rows that have their pilots at the same places, r3: comb; r6: their sum there"""
    for _ in range(per):
        k.st(k.alu("vand", k.alu("vadd16", k.alu("vadd16", k.ld(0), k.ld(1)), k.ld(2)), k.ld(3)), 6)


@kernel(10)
def grid_more(k, per):
    """And r5: the sum so far"""
    for _ in range(per):
        k.st(k.alu("vxor", k.alu("vand", k.alu("vadd16", k.alu("vadd16", k.ld(0), k.ld(1)), k.ld(2)), k.ld(3)), k.ld(5)), 6)


@kernel(10, "vo3")
def hold(k, per):
    """r0, r1, r2: the grid one place before, here, one after; r3: less their sum, of which only one is not 0. vo3 = 0"""
    for _ in range(per):
        k.st(k.alu("vsub16", "vo3", k.alu("vadd16", k.alu("vadd16", k.ld(0), k.ld(1)), k.ld(2))), 3)


W = [f"vi{6 + i}" for i in range(6)]                 # two taps' weights, 3 vectors each


@kernel(12, *W)
def taps_first(k, per):
    """r1, r2: what is held, for two taps; r3"""
    for i in range(per):
        k.st(k.alu("vadd16", k.mul(k.ld(1), W[i % 3]), k.mul(k.ld(2), W[3 + i % 3])), 3)


@kernel(6, *W)
def taps_more(k, per):
    """And r0: the sum so far"""
    for i in range(per):
        k.st(k.alu("vadd16", k.alu("vadd16", k.mul(k.ld(1), W[i % 3]), k.mul(k.ld(2), W[3 + i % 3])), k.ld(0)), 3)


@kernel(6, "vi6", "vi7", "vi8", "vi9", "vi10", "vi11")
def taps_last(k, per):
    """r0: the sum so far, r1: the last tap's; r3: the channel. vi6, vi7 = -8191, 8191; vi8 = 6; vi9 to vi11: weights; vc0 = 2"""
    for i in range(per):
        k.st(k.shr(clip(k, k.alu("vadd16", k.alu("vadd16", k.mul(k.ld(1), W[3 + i % 3]), k.ld(0)), "vi8"), "vi6", "vi7"), 0, "lshiftw"), 3)


# -- carriers to soft values
@kernel(10, "vi7", "vi10", "vi11")
def equal_one(k, per):
    """r0: a row, r1: the channel; r2: the tones, r3: `gain`, the lower half only. vi7 = -32767, vi10 = low halves, vi11 = the phase; vc0 = -2"""
    for _ in range(per):
        h = k.ld(1)
        k.st(k.mul(k.alu("vmax16", k.mul(k.ld(0), h), "vi7"), "vi11"), 2)
        k.st(k.alu("vand", k.mul(h, k.shr(h, 0)), "vi10"), 3)


@kernel(5, "vi9", "vi10", "vi11")
def equal_two(k, per):
    """r0, r1: two rows, r2, r3: both channels; r5, r6: two symbols' tones, r7: gain. vi9, vi11 = the phases"""
    for _ in range(per):
        y0, y1, h0, h1 = k.mul(k.ld(0), "vi9"), k.mul(k.ld(1), "vi11"), k.ld(2), k.ld(3)
        k.st(k.alu("vadd16", k.mul(y0, h0), k.mul(h1, y1)), 5)
        k.st(k.alu("vsub16", k.mul(y0, h1), k.mul(h0, y1)), 6)
        k.st(k.alu("vand", k.alu("vadd16", k.mul(h0, k.shr(h0, 0)), k.mul(h1, k.shr(h1, 0))), "vi10"), 7)


SOFT = ("vi6", "vi7", "vi10")                       # -LIMIT, LIMIT, low halves


def _less_size(k, b, x):
    """b - |x|. vc1 = -15"""
    return k.alu("vsub16", b, negated(k, x, k.shr(x, 1)))


@kernel(10, *SOFT)
def soft1(k, per):
    """r0: tones; r2: soft values"""
    for _ in range(per):
        k.st(clip(k, negated(k, k.ld(0), "vi10"), "vi6", "vi7"), 2)


@kernel(5, *SOFT, "vi11")
def soft2(k, per):
    """... r1: gain; r2, r3: soft values of the first and the second bits. vi11 = the border's place"""
    for _ in range(per):
        x = negated(k, k.ld(0), "vi10")
        k.st(clip(k, x, "vi6", "vi7"), 2)
        k.st(clip(k, _less_size(k, k.mul(k.ld(1), "vi11", conj=False), x), "vi6", "vi7"), 3)


@kernel(5, *SOFT, "vi11", "vi9")
def soft3(k, per):
    """... r5: the third bits'. vi9 = the inner border's place"""
    for _ in range(per):
        x, g = negated(k, k.ld(0), "vi10"), k.ld(1)
        k.st(clip(k, x, "vi6", "vi7"), 2)
        outer = _less_size(k, k.mul(g, "vi11", conj=False), x)
        k.st(clip(k, outer, "vi6", "vi7"), 3)
        k.st(clip(k, _less_size(k, k.mul(g, "vi9", conj=False), outer), "vi6", "vi7"), 5)


@kernel(10, "vi7")
def plane_first(k, per):
    """r0: soft values, r1: a symbol of the block's first half in its plane. vi7 = 0x00ff00ff"""
    for _ in range(per):
        k.st(k.alu("vand", k.ld(0), "vi7"), 1)


@kernel(10, "vi7")
def plane_second(k, per):
    """The other half, into the upper bytes, which are 0. r2 = r1; vi7 = 0xff00ff00, vc0 = 8"""
    for _ in range(per):
        k.st(k.alu("vxor", k.alu("vand", k.shr(k.ld(0), 0, "lshift"), "vi7"), k.ld(2)), 1)


# -- a pair
@kernel(4, "vi7")
def cells(k, per):
    """r0: a pair's table, r2: the kinds' addresses; r1: the cells'. vc1 = 2, vc2 = -14; vi7 = 0xfffc"""
    for _ in range(per):
        w = k.ld(0)
        for vc in (1, 2):
            k.st(k.alu("vadd32", k.alu("vand", k.shr(w, vc, "lshift"), "vi7"), k.ld(2)), 1)


@kernel(2, "vi6", "vi7")
def pick(k, per):
    """r0: a pair's table, r1: the cells' words; r2: the pair's soft values, p's in the low halves. vc0 = 16, vc1 = -16, vc2 = -8, vc3 = 8;
    vi6 = low halves, vi7 = high ones"""
    w = k.ld(0)
    sign = lambda x: k.shr(k.shr(x, 2), 2)          # 16 times the highest bit
    turn, q = sign(w), sign(k.alu("vadd16", w, w))
    for mine, other, there, back in (("vi6", "vi7", 1, 0), ("vi7", "vi6", 0, 1)):
        x = k.ld(1)
        # The half that is wanted into `mine`, then into both
        if mine == "vi6":
            half = k.alu("vxor", x, k.alu("vand", k.alu("vxor", x, k.shr(x, there, "lshift")), q))
        else:
            half = k.alu("vxor", k.shr(x, there, "lshift"), k.alu("vand", k.alu("vxor", x, k.shr(x, there, "lshift")), q))
        half = k.alu("vand", half, mine)
        both = k.alu("vxor", half, k.shr(half, back, "lshift"))
        # Its lower byte is the first word's, or the second's where they change places
        t = k.alu("vand", turn, mine)
        t = k.alu("vxor", t, k.shr(t, back, "lshift"))
        upper = k.alu("vxor", t, "vi7")
        low = k.shr(both, 3, "lshiftw")
        k.st(k.shr(k.alu("vxor", low, k.alu("vand", k.alu("vxor", low, both), upper)), 2), 2)


# ---- scalar parts. a13 to a15 and r4 are for the ways to things
def to_r(a: ca.CevaAsm, reg: int, r: int) -> None:
    a.mov_a_to_sc(reg, f"r{r}")
    a.nop(3)


def pointers(a: ca.CevaAsm, *at: int | None) -> None:
    for r, v in enumerate(at):
        if v is not None:
            a.mov32_r(v, r)
    a.nop(3)


def shifts(a: ca.CevaAsm, **vc: int) -> None:
    for name, v in vc.items():
        a.vmovi(v, int(name[2]))
    a.nop(3)


def said(a: ca.CevaAsm, name: str, *to: int | None) -> None:
    """The host's words from JOB cell `name` on into pointer registers. Uses a5 to a11"""
    a.mov32_r(job(name), 4)
    a.nop(3)
    for i in range(len(to)):
        a.ldw(4, 5 + i, post_inc=True)
    a.nop(5)
    for i, r in enumerate(to):
        if r is not None:
            a.mov_a_to_sc(5 + i, f"r{r}")
    a.nop(3)


def said_vectors(a: ca.CevaAsm, name: str, *to: str) -> None:
    """The host's words, each into all of a vector"""
    for i, v in enumerate(to):
        load(a, job(name) + 4 * i, 0)
        a.nop(1)
        fill(a, 0, v)


JOB = ("SIZE", 5, "SHIFT", 1, "ROW", 2, "FOLLOW", 3, "GRID0", 24, "GRID1", 24, "H", 2, "PHASE0", 5, "PHASE1", 5, "EQUAL", 4, "TURN", 2, "BORDER", 2, "MOD", 1, "PLANE", 6, "SECOND", 1)
JOB_AT = {name: sum(JOB[1:2 * i:2]) for i, name in enumerate(JOB[::2])}
assert 4 * sum(JOB[1::2]) <= 384
OUT = {"follow": 0, "phase0": 4, "phase1": 6}


def job(name: str) -> int:
    return M.job + 4 * JOB_AT[name]


def emit_sub_across(a: ca.CevaAsm) -> None:
    """r1: 16 words. sub_sum: a0 = their sum. Uses all but a12..a14"""
    keep = [r for r in range(16) if r not in (12, 13, 14)]
    a.label("sub_sum")
    a.mov32_d(0, 0)
    a.nop(4)
    for _ in range(2):
        for i in range(1, 9):
            a.ldw(1, keep[i], post_inc=True)
        a.nop(5)
        for step in (4, 2, 1):
            for i in range(1, step + 1):
                a.add(keep[i], keep[i + step], keep[i])
            a.nop(5)
        a.add(0, keep[1], 0)
        a.nop(5)
    a.ret()
    a.nop(2)


def emit_sub_turns(a: ca.CevaAsm) -> None:
    """avatar_turns_at() for 2048 places: r5 = the 64 fine ones and then the 32 coarse ones; TURNS"""
    a.label("sub_turns")
    a.mov32_r(64, "s0")
    a.nop(3)
    for i in range(4):
        a.vlddw(5, f"vi{8 + i}", mode="s0")
    a.mov32_r(M.splat, 1)
    a.nop(2)
    # A coarse one into all of a vector: 5 packets each, a load to its store 10
    a.mov32_d(31, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep("splat_end")
    a.ldw(5, 0, post_inc=True)
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(1)
    a.vfill(0, "vi0")
    a.label("splat_end")
    a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    pointers(a, M.splat, M.turns)
    loop(a, "turns", FFT // 16, "turns_end")
    a.ret()
    a.nop(2)


def fourstep(a: ca.CevaAsm, spec: kern.FftSpec = SPEC) -> None:
    call = a.call_label
    a.call_label = lambda name: call({"sub_r4_stage0_v2_nosc": "sub_r4_stage0_v2_div2"}.get(name, name))
    try:
        kern.emit_fourstep_fft_body(a, spec, M.fft_tables, M.fft_arg, M.fft_out, M.fft_scr)
    finally:
        a.call_label = call


def fft_cells(a: ca.CevaAsm, x: int, y: int) -> None:
    for v, cell in ((x, M.fft_arg), (y, M.fft_out), (M.scratch, M.fft_scr)):
        a.mov32_d(v, 2)
        a.nop(5)
        store(a, 2, cell)


def emit_row(a: ca.CevaAsm, turned=None) -> None:
    """`turned`: what goes between the samples' turns and the transform (build_avatar_dsp.py: the way to the start signal's job)"""
    a.label("row")
    said_vectors(a, "SIZE", *SIZE)
    load(a, job("SHIFT"), 3)
    a.nop(1)
    a.mov_a_to_a(0, 3)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    pointers(a, M.samples, M.samples)
    if_negative(a, 3, "size_down", 7)
    loop(a, "size_up", FFT // 16, "size_up_end")
    jump(a, "sized")
    a.label("size_down")
    loop(a, "size_down", FFT // 16, "size_down_end")
    a.label("sized")
    a.mov32_r(M.carrier, 5)
    a.nop(3)
    a.call_label("sub_turns")
    a.nop(3)
    pointers(a, M.samples, M.turns, M.samples)
    loop(a, "turned", FFT // 16, "turned_end")
    if turned:
        turned()
    a.label("fft")
    fft_cells(a, M.samples, M.bins)
    fourstep(a)
    a.label("tones")
    a.mov32_r(M.delay, 5)
    a.nop(3)
    a.call_label("sub_turns")
    a.nop(3)
    # Nothing at K = 0 and above 864: turns of 0
    a.mov32_d(0, 0)
    a.mov32_r(M.turns + 4 * MID, 1)
    a.mov32_r(M.turns + 4 * (2 * MID + 1), 2)
    a.nop(5)
    a.stw(0, 1)
    for _ in range(ROW - 2 * MID - 1):
        a.stw(0, 2, post_inc=True)
    a.nop(2)
    for i, (bins, n) in enumerate(((M.bins + 4 * (FFT - MID), 0), (M.bins, MID))):
        said(a, "ROW", 3, 2)
        for reg, r in ((5, 3), (6, 2)) if n else ():
            a.mov32_d(4 * n, 15)
            a.nop(5)
            a.add(reg, 15, reg)
            a.nop(5)
            to_r(a, reg, r)
        pointers(a, bins, M.turns + 4 * n)
        loop(a, "tones", 56, f"tones{i}_end")      # the first goes two vectors on, which the second does again
    a.label("row_stop")
    a.nop(4)
    a.halt()


def emit_sums(a: ca.CevaAsm, at: int, total: str, out: int) -> None:
    """I and Q from the vectors at `at` and `at` + 768 to the cells OUT + 4 * out"""
    for i in range(2):
        pointers(a, at + 768 * i, M.acc + 1536)
        once(a, total)
        pointers(a, None, M.acc + 1536)
        a.call_label("sub_sum")
        a.nop(3)
        store(a, 0, M.out + 4 * (out + i))


def emit_follow(a: ca.CevaAsm) -> None:
    a.label("follow")
    fill_const(a, -4095 & 0xFFFF | (-4095 & 0xFFFF) << 16, "vi6")
    fill_const(a, 4095 * 0x10001, "vi7")
    shifts(a, vc0=3, vc1=16, vc2=-16)
    a.mov32_r(M.acc, 3)
    a.mov32_r(M.acc + 768, 5)
    said(a, "FOLLOW", 0, 1, 2)                     # from K = -863 on: -864 has no pilot, and two times 54 vectors are the rest
    loop(a, "against", 108, "against_end")
    for i in range(2):
        emit_sums(a, M.acc + 384 * i, "total6", OUT["follow"] + 2 * i)
    a.label("follow_stop")
    a.nop(4)
    a.halt()


def emit_edge(a: ca.CevaAsm, label: str, weights: int, vecs: int, first: int) -> None:
    """The outermost vectors: EDGE_TAPS places of the pilots' grid from the one that is held at `first` on, each into a vector, times its
    weights. a12: where to"""
    v, w = [f"vi{1 + i}" for i in range(vecs)], [f"vi{8 + i}" for i in range(vecs)]
    fill_const(a, 6 * 0x10001, "vi0")
    a.nop(2)
    for x in v:
        a.vxor(x, x, x)
    a.nop(3)
    for x in v:
        a.vadd16(x, "vi0", x)
    a.nop(3)
    a.mov32_r(64, "s0")
    a.mov32_r(first, 2)
    a.mov32_r(weights, 3)
    repeat(a, EDGE_TAPS, f"{label}_end")
    a.ldw(2, 0, post_inc=True)
    for _ in range(2):
        a.ldw(2, 14, post_inc=True)
    a.nop(2)
    a.vmova_a0_vc0()
    a.vlddw(3, w[0], mode="s0")
    a.vfill(0, "vi4")
    for x in w[1:]:
        a.vlddw(3, x, mode="s0")
    a.nop(3 - vecs)
    for x in w:
        a.vmpyxp("vi4", x, x)
    a.nop(5 - vecs)
    for i, x in enumerate(w):
        if i == vecs - 1:
            a.label(f"{label}_end")
        a.vadd16(v[i], x, v[i])
    a.nop(4)
    fill_const(a, -8191 & 0xFFFF | (-8191 & 0xFFFF) << 16, "vi6")
    fill_const(a, 8191 * 0x10001, "vi7")
    shifts(a, vc0=2)
    to_r(a, 12, 1)
    for x in v:
        a.pkt(ca.enc_vb_minmax("vmin16", x, "vi7", x))
    a.nop(2)
    for x in v:
        a.pkt(ca.enc_vb_minmax("vmax16", x, "vi6", x))
    a.nop(2)
    for x in v:
        a.vshiftw(x, 0, x, logical=True)
    a.nop(3)
    for x in v:
        a.vstdw(x, 1, mode="s0")
    a.nop(2)


def emit_port(a: ca.CevaAsm, port: int, two: bool) -> None:
    """The channel of one port: the grid of 9 symbols or 9 pairs, or 3, and the filter. Every way there has three rows with pilots at the same places; over 3 symbols
    they are the same row thrice"""
    lab = lambda s: f"port{port}_{s}"
    for i in range(6 if two else 3):
        a.mov32_r(M.grid, 5)
        a.mov32_r(M.grid, 6)
        a.mov32_r(job(f"GRID{port}") + 16 * i, 4)
        a.nop(3)
        for k in range(4):
            a.ldw(4, 8 + k, post_inc=True)
        a.nop(5)
        for k in range(4):
            a.mov_a_to_sc(8 + k, f"r{k}")
        a.nop(3)
        loop(a, "grid_more" if i else "grid_first", VECS, lab(f"grid{i}_end"))
    a.vxor("vo3", "vo3", "vo3")
    a.nop(2)
    pointers(a, M.grid - 4, M.grid, M.grid + 4, M.held)
    loop(a, "hold", VECS, lab("hold_end"))
    acc = M.z                                       # not in use yet
    for t in range(0, TAPS, 2):
        a.mov32_r(M.tap + 192 * t, 5)
        a.mov32_r(64, "s0")
        a.nop(3)
        last = t == TAPS - 1
        for i in range(3 if last else 6):
            a.vlddw(5, f"vi{(9 if last else 6) + i}", mode="s0")
        held = lambda k: M.held + 12 * (k - TAPS // 2)
        if last:
            fill_const(a, -8191 & 0xFFFF | (-8191 & 0xFFFF) << 16, "vi6")
            fill_const(a, 8191 * 0x10001, "vi7")
            fill_const(a, 6 * 0x10001, "vi8")
            shifts(a, vc0=2)
            pointers(a, acc, held(t))
            load(a, job("H") + 4 * port, 12)
            a.nop(1)
            to_r(a, 12, 3)
        else:
            pointers(a, acc, held(t), held(t + 1), acc)
        loop(a, "taps_last" if last else "taps_more" if t else "taps_first", INNER, lab(f"tap{t}_end"))
    place = lambda j: M.held + 4 * (3 * j + 2)      # where pilot place j is
    emit_edge(a, lab("low"), M.low, LOW, place(0))
    a.mov32_d(64 * 106, 15)
    a.nop(5)
    a.add(12, 15, 12)
    a.nop(5)
    emit_edge(a, lab("high"), M.high, HIGH, place(576 - EDGE_TAPS))


def emit_channel(a: ca.CevaAsm, two: bool) -> None:
    a.label("channel")
    for port in range(1 + two):
        load(a, job("H") + 4 * port, 0)             # 0: this port is silent
        a.nop(1)
        if_zero(a, 0, f"port{port}_silent")
        emit_port(a, port, two)
        a.label(f"port{port}_silent")
        a.nop(1)
    a.label("phase")
    for s in range(1 + two):
        fill_const(a, -4095 & 0xFFFF | (-4095 & 0xFFFF) << 16, "vi6")
        fill_const(a, 4095 * 0x10001, "vi7")
        fill_const(a, 32767, "vi11")
        a.vxor("vo3", "vo3", "vo3")
        shifts(a, vc0=3, vc1=16, vc2=-16)
        said(a, f"PHASE{s}", *((0, 1, 2, 6, 7) if two else (0, 1, 2)))
        a.mov32_r(M.acc, 3)
        a.mov32_r(M.acc + 768, 5)
        a.nop(3)
        loop(a, "phase_two" if two else "phase_one", 108, f"phase{s}_end")
        emit_sums(a, M.acc, "total12", OUT[f"phase{s}"])
    a.label("channel_stop")
    a.nop(4)
    a.halt()


def emit_soft(a: ca.CevaAsm, two: bool) -> None:
    a.label("soft")
    fill_const(a, 0xFFFF, "vi10")
    if two:
        said_vectors(a, "TURN", "vi9", "vi11")
        shifts(a, vc0=-2)
        a.mov32_r(M.z, 5)
        a.mov32_r(M.z + RB, 6)
        a.mov32_r(M.gain, 7)
    else:
        said_vectors(a, "TURN", "vi11")
        fill_const(a, 0x80018001, "vi7")
        shifts(a, vc0=-2)
    said(a, "EQUAL", 0, 1, 2, 3)
    if two:                                         # (said() has r4 only)
        loop(a, "equal_two", VECS, "equal_end")
    else:
        a.mov32_r(M.z, 2)
        a.mov32_r(M.gain, 3)
        a.nop(3)
        loop(a, "equal_one", VECS, "equal_end")
    for s in range(1 + two):
        lab = lambda x: f"demap{s}_{x}"
        a.label(lab("begin"))
        fill_const(a, 0xFFFF, "vi10")
        fill_const(a, (-LIMIT & 0xFFFF) * 0x10001, "vi6")
        fill_const(a, LIMIT * 0x10001, "vi7")
        said_vectors(a, "BORDER", "vi11", "vi9")
        shifts(a, vc1=-15)
        load(a, job("MOD"), 12)
        a.nop(1)
        for kinds in (1, 2, 3):
            a.cmp_eq_imm4(12, kinds, pr=0)
            a.nop(3)
            a.br(lab(f"mod{kinds}"), cc="pr0")
            a.nop(4)
        for kinds in (1, 2, 3):
            a.label(lab(f"mod{kinds}"))
            a.mov32_r(M.v[2], 5)
            pointers(a, M.z + s * RB, M.gain, M.v[0], M.v[1])
            loop(a, f"soft{kinds}", VECS, lab(f"soft{kinds}"))
            jump(a, lab("planes"))
        a.label(lab("planes"))
        load(a, job("SECOND"), 11)
        a.nop(1)
        if_zero(a, 11, lab("mask"))
        fill_const(a, 0xFF00FF00, "vi7")
        shifts(a, vc0=8)
        jump(a, lab("masked"))
        a.label(lab("mask"))
        fill_const(a, 0x00FF00FF, "vi7")
        a.label(lab("masked"))
        for kind in range(3):
            load(a, job("PLANE") + 4 * (3 * s + kind), 9)
            a.nop(1)
            if_zero(a, 9, lab("end"))
            to_r(a, 9, 1)
            to_r(a, 9, 2)
            a.mov32_r(M.v[kind], 0)
            a.nop(3)
            if_zero(a, 11, lab(f"first{kind}"))
            loop(a, "plane_second", VECS, lab(f"second{kind}_end"))
            jump(a, lab(f"stored{kind}"))
            a.label(lab(f"first{kind}"))
            loop(a, "plane_first", VECS, lab(f"first{kind}_end"))
            a.label(lab(f"stored{kind}"))
        a.label(lab("end"))
        a.nop(1)
    a.label("soft_stop")
    a.nop(4)
    a.halt()


def emit_pair(a: ca.CevaAsm) -> None:
    a.label("pair")
    fill_const(a, 0xFFFC, "vi7")
    fill_const(a, M.planes[0], "vi0")
    a.mov32_r(64, "s0")
    pointers(a, M.map, M.addr, M.kind_at, M.addr + 4 * N)
    for _ in range(2):                              # the gather reads on a little
        a.vstdw("vi0", 3, mode="s0")
    a.nop(2)
    shifts(a, vc1=2, vc2=-14)
    loop(a, "cells", N // 32, "cells_end")
    a.mov32_r(M.addr, 4)
    a.mov32_r(M.raw - 4 * wk.GATHER_LAG, 5)
    a.mov32_d(wk.gather_passes(N) - 1, 1)
    a.nop(5)
    a.call_label("gather")
    a.nop(8)
    fill_const(a, 0xFFFF, "vi6")
    fill_const(a, 0xFFFF0000, "vi7")
    shifts(a, vc0=16, vc1=-16, vc2=-8, vc3=8)
    pointers(a, M.map, M.raw, M.raw)
    loop(a, "pick", N // 16, "pick_end")
    # The decoder's constants, ldpc.Place.consts(): a block's symbols have been there
    fill_const(a, ldpc.CAP * 0x10001, "vi0")
    a.vxor("vi1", "vi1", "vi1")
    a.mov32_r(64, "s0")
    pointers(a, M.place.first)
    for v in range(3 * ldpc.VECS):
        a.vstdw("vi1" if v % 3 == 2 else "vi0", 0, mode="s0")
    a.nop(2)
    avatar_ldpc.emit_decode(a, M, M.code, avatar_ldpc.HALVES["avatar"])
    a.nop(4)
    a.label("pair_stop")
    a.nop(4)
    a.halt()


PMEM = 0x1000


def emit_subs(a: ca.CevaAsm) -> None:
    emit_sub_across(a)
    emit_sub_turns(a)
    wk.emit_sub_gather(a, "gather", M.planes[0])
    ldpc.emit_check(a, "check", M.code, M.place)
    ldpc.emit_pass(a, "pass", M.place)
    kern.emit_sub_transpose_vtrans(a)
    kern.emit_sub_r4_stage0_v2(a, True, "sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, True, "sub_r4_stage2_v2_div4")
    kern.emit_sub_fft_stage(a, 2, True, "sub_stage_v2_div2")
    kern.emit_sub_stage_tw2d_v2(a)
    kern.emit_sub_r4_stage0_v4(a, True, "sub_r4_stage0_v4_div2")
    kern.emit_sub_r4_stage2_v4(a, True, "sub_r4_stage2_v4_div4")
    kern.emit_sub_fft_stage(a, 4, True, "sub_stage_v4_div2")


def program(two: bool) -> tuple[ca.CevaAsm, list[int]]:
    a = ca.CevaAsm(PMEM)
    a.vec_init(enable_stride=True, include_modg=True)
    a.sp_init_dmem()
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    a.label("ready")
    a.nop(4)
    a.halt()
    emit_row(a)
    emit_follow(a)
    emit_channel(a, two)
    emit_soft(a, two)
    emit_pair(a)
    emit_subs(a)
    _, words = a.finalize()
    return a, words


# ---- the C code
class Ci32(ctypes.Structure):
    _fields_ = [("i", ctypes.c_int32), ("q", ctypes.c_int32)]


class Plan(ctypes.Structure):
    """avatar_row_plan"""
    _fields_ = [("window", ctypes.c_int), ("carrier", ctypes.c_uint32 * 96), ("delay", ctypes.c_uint32 * 96)]


class Tables(ctypes.Structure):
    """avatar_front_tables"""
    _fields_ = [("ports", ctypes.c_int), ("signs", ctypes.c_uint32 * (ROW + 31)), ("comb", ctypes.c_uint32 * (ROW + 18) * 2), ("tap", ctypes.c_uint32 * (48 * TAPS)),
                ("low", ctypes.c_uint32 * (16 * LOW * EDGE_TAPS)), ("high", ctypes.c_uint32 * (16 * HIGH * EDGE_TAPS)), ("kind", ctypes.c_uint32 * N),
                ("cells", ctypes.c_uint32 * 1152 * 24)]


SOURCES = ("avatar_front.c", "avatar_rx.c", "avatar_phy.c", "avatar_fft.c", "avatar_code.c")


def c_code() -> ctypes.CDLL:
    with tempfile.TemporaryDirectory() as tmp:
        lib = pathlib.Path(tmp) / "front.so"
        subprocess.run(["cc", "-std=c11", "-O2", "-shared", "-fPIC", "-DAVATAR_FRONT_LIB", "-I", str(ROOT / "include"), "-o", str(lib),
                        *(str(ROOT / "service" / x) for x in SOURCES), str(ROOT / "test" / "avatar_front_test.c"), "-lm"], check=True)
        c = ctypes.CDLL(str(lib))
    c.avatar_test_burst.argtypes = [ctypes.c_int, ctypes.c_int, *[ctypes.c_double] * 7, ctypes.c_int]
    c.avatar_test_air.restype = ctypes.c_void_p
    return c


class Sim(ceva_sim.CevaSim):
    """Vectors are stored at multiples of 64 only, and calls are one deep (upstream's build_fpvos_burst.py: so it is on the goggles)."""
    here = 0

    def _exec_vstdw(self, vk, ptr, mode_bits, pc):
        assert self.sc[ptr] % 64 == 0, f"a vector stored at {self.sc[ptr]:#x}, PC {pc:#x}"
        super()._exec_vstdw(vk, ptr, mode_bits, pc)

    def _exec_packet(self, idx, pc):
        n = super()._exec_packet(idx, pc)
        assert len(self._ret_stack) <= 1, f"nested SQ.call at PC {pc:#x}"
        self.here = self.base_addr + 2 * n
        return n


IN_ROW = np.array([i if i < MID else i + 1 for i in range(TONES)])      # avatar_carrier()'s places in a row
word = lambda i, q: (i & 0xFFFF) | (q & 0xFFFF) << 16


class Front:
    """The programs in the simulator beside the C code, and what the host does between them. The samples are in the C code's own buffer."""
    def __init__(self, c: ctypes.CDLL, mod: int, two: bool) -> None:
        self.c, self.mod, self.two, self.per, self.t = c, mod, two, 1 + two, Tables()
        c.avatar_front_tables_make(ctypes.byref(self.t), mod, self.per)
        self.off = 0
        self.took: dict[str, int] = {}
        self.signs = [np.frombuffer(self.t.signs, np.uint32)[31 - r % 32:][IN_ROW] != 0 for r in range(32)]
        self.begin()

    def constants(self) -> tuple[tuple[int, bytes], ...]:
        """What the DSP needs in its memory for good, and for one modulation"""
        return tuple((at, bytes(what)) for at, what in (
            (M.signs, self.t.signs), (M.comb[0], self.t.comb[0]), (M.comb[1], self.t.comb[1]), (M.tap, self.t.tap), (M.low, self.t.low), (M.high, self.t.high),
            (M.fft_tables.base_dmem, M.fft_tables.blob), (M.decode, M.code_blob)))

    def kinds(self) -> bytes:
        return struct.pack(f"<{N}I", *(M.planes[0] + v for v in self.t.kind))

    def begin(self) -> None:
        self.a, words = program(self.two)
        self.words = len(words)
        s = self.s = Sim(words, base_addr=PMEM, strict_timing=True)
        for at, what in (*self.constants(), (M.kind_at, self.kinds())):
            s.load_bytes(at, what)
        s.write_u32(M.most, avatar_ldpc.PASSES)
        s.run(start_addr=PMEM, stop_at={self.a.labels["ready"]}, max_packets=1000)

    def open(self, there: tuple[int, int, bool] | None) -> None:
        """`there`: a signal of somebody else's: first symbol, end, start signal (avatar_test_open_file())"""
        self.first, self.end, self.wide = 0, SYMBOLS, True
        if there is None:
            self.c.avatar_test_open(self.mod, self.per)
        else:
            self.wide = self.c.avatar_test_open_file(self.mod, self.per, *there)
            assert self.wide >= 0
            self.first, self.end = there[:2]
        at = [ctypes.c_void_p() for _ in range(4)]
        self.c.avatar_test_get(*map(ctypes.byref, at))
        view = lambda p, shape: np.ctypeslib.as_array(ctypes.cast(p, ctypes.POINTER(ctypes.c_int16)), shape)
        self.row, self.h = view(at[0], (SYMBOLS, TONES, 2)), view(at[1], (2, 4, TONES, 2))
        self.z, self.gain = view(at[2], (BLOCK, 1536, 2)), view(at[3], (BLOCK, 1536))

    def say(self, name: str, *v: int) -> None:
        self.s.load_bytes(job(name), struct.pack(f"<{len(v)}I", *(x & 0xFFFFFFFF for x in v)))

    def go(self, *parts: str) -> int:
        """A program from its first label to its last; packets of each part"""
        s, at, here, began = self.s, self.a.labels, parts[0], self.s.pkt
        while here != parts[-1]:
            was, ends = s.pkt, {at[p]: p for p in parts if p != here}
            s.run(start_addr=at[here], stop_at=set(ends), max_packets=s.pkt + 10 ** 6)
            self.took[here] = self.took.get(here, 0) + s.pkt - was
            here = ends[s.here]
        return s.pkt - began

    def of(self, at: int) -> np.ndarray:
        """A row's carriers, without the empty one"""
        return np.frombuffer(self.s.dump_bytes(at, RB), np.int16).reshape(-1, 2)[IN_ROW]

    def same(self, what: str, got: np.ndarray, want: np.ndarray, where) -> None:
        if not np.array_equal(got, want):
            bad = np.argwhere(got != want)
            raise AssertionError(f"{what}, {where}: {len(bad)} differ, the first at {tuple(bad[0])}: {got[tuple(bad[0])]}, in C {want[tuple(bad[0])]}")

    def put(self, at: int, window: np.ndarray) -> None:
        """The samples from the burst's `at` on to the program"""
        self.s.load_bytes(M.samples, window.tobytes())

    def table(self, p: int) -> None:
        self.s.load_bytes(M.map, bytes(self.t.cells[p]))

    row_at = staticmethod(lambda r: M.rows + r % RING * RB)

    def make_row(self, r: int) -> None:
        lock, p = (ctypes.c_int32 * 3)(), Plan()
        self.c.avatar_test_lock(lock)
        at = self.c.avatar_test_row(r, ctypes.byref(p))
        up, dc = lock[0], word(lock[1], lock[2])
        before = min((FULL >> up) + 1, 32767) if up >= 0 else 32767
        both = lambda v: (v & 0xFFFF) * 0x10001
        self.say("SIZE", both(-before), both(before), both(-FULL), both(FULL), dc)
        self.say("SHIFT", up)
        self.say("ROW", self.row_at(r), M.signs + 4 * (31 - r % 32))
        samples = np.frombuffer(ctypes.string_at(self.c.avatar_test_air(), 4 * BURST), np.uint32)
        window = np.zeros(FFT, np.uint32)                       # what is before the burst and behind it counts as 0
        i = np.arange(at, at + FFT)
        ok = (i >= 0) & (i < len(samples))
        window[ok] = samples[i[ok]]
        self.put(at, window)
        self.s.load_bytes(M.carrier, bytes(p.carrier))
        self.s.load_bytes(M.delay, bytes(p.delay))
        self.go("row", "fft", "tones", "row_stop")
        want = np.where(self.signs[r % 32][:, None], -self.row[r], self.row[r])
        self.same("row", self.of(self.row_at(r)), want, r)
        assert self.s.read_u32(self.row_at(r) + 4 * MID) == 0

    def follow(self, r: int) -> None:
        half = (Ci32 * 2)()
        if not self.c.avatar_test_follow(r, half):
            return
        lag = 3 * self.per
        self.say("FOLLOW", self.row_at(r) + 4, self.row_at(r - lag) + 4, comb(pilot_first(self.two, r), 9) + 4)
        self.go("follow", "follow_stop")
        assert self.s.dump_bytes(M.out, 16) == bytes(half), ("follow", r)

    def symbols(self, r: int, wide: bool) -> None:
        """Channel and soft values of symbol r, or of r and the next one"""
        sums, turn = (Ci32 * 2)(), (ctypes.c_uint32 * 2)()
        self.c.avatar_test_channel(r, int(wide), sums, turn)
        w, per, two = 9 if wide else 3, self.per, self.two
        first = min(max(r // per - w // 2, self.first // per), self.end // per - w)
        ports = [p for p in range(per) if not self.off >> p & 1]
        for port in ports:
            ways = []
            for odd in range(per):
                for k in range(3):
                    rows = [per * (first + k + 3 * j * wide) + odd for j in range(3)]
                    places = {port_first(q, port) if two else pilot_first(False, q) for q in rows}
                    assert len(places) == 1
                    ways += [self.row_at(q) for q in rows] + [comb(places.pop(), 18 if two else 9)]
            self.say(f"GRID{port}", *ways)
        h = [M.h[r // per & 1] + p * RB if p in ports else M.none for p in range(per)]
        self.say("H", *(x if x != M.none else 0 for x in h))
        for s in range(per):
            pilots = [comb(port_first(r + s, p), 18) + 4 for p in (0, 1)] if two else [comb(pilot_first(False, r), 9) + 4]
            self.say(f"PHASE{s}", self.row_at(r + s) + 4, *(x for p in range(per) for x in (h[p] + 4, pilots[p])))
        self.go("channel", "phase", "channel_stop")
        for p in range(per):
            self.same(f"channel {p}", self.of(h[p]), self.h[p, 0], r)
        assert self.s.dump_bytes(M.out + 16, 8 * per) == bytes(sums)[:8 * per], ("phase", r)
        if r < HEADER:
            return
        k, kinds = (r - HEADER) % BLOCK, BITS[self.mod] // 2
        self.say("EQUAL", *(self.row_at(r + s) for s in range(per)), *h)
        self.say("TURN", *turn)
        self.say("BORDER", *(b * 0x10001 for b in BORDER[self.mod]))
        self.say("MOD", kinds)
        self.say("PLANE", *(M.planes[i] + (k + s) % HALF * RB if i < kinds and s < per else 0 for s in (0, 1) for i in range(3)))
        self.say("SECOND", int(k >= HALF))
        self.go("soft", "demap0_begin", "soft_stop")
        data = [i for i in range(TONES) if (IN_ROW[i] - pilot_first(two, r)) % 9]
        for s in range(per):
            self.same("tones", self.of(M.z + s * RB)[data], self.z[k + s], r + s)
        self.same("gain", self.of(M.gain)[data][:, 0], self.gain[k], r)

    def pair(self, p: int) -> dict:
        s, soft = self.s, np.zeros((2, N), np.int16)
        for w in (0, 1):
            self.c.avatar_test_words(self.mod, p + w * 4 * BITS[self.mod], soft[w].ctypes.data_as(ctypes.c_void_p))
        turn = ldpc.frames(M.code)
        lanes = np.array([96 * (i // 96) + (i + turn[i // 96]) % 96 for i in range(N)])
        self.table(p)
        self.go("pair", "fetched", "pair_stop")
        # the decoder leaves RAW as it was
        self.same("a pair's soft values", np.frombuffer(s.dump_bytes(M.raw, 4 * N), np.int16).reshape(-1, 2), soft[:, lanes].T, p)
        halves = lambda v: [v & 0xFFFF, v >> 16]
        code = avatar_ldpc.CODE
        return dict(data=wk.unpack([s.read_u32(M.result + 64 + 4 * i) for i in range(16 * wk.OUT_VECS[code])], code),
                    fails=halves(s.read_u32(M.fails)), passes=s.read_u32(M.tries))

    def burst(self, blocks: tuple = (0, 1, 2, 3), narrow: tuple = (), done=None, there: tuple[int, int, bool] | None = None) -> None:
        """Rows and channels in the order in which they come on air, as in avatar_receive_locked(). `narrow`: blocks that are done again over 3 symbols, from the
        rows that are still there; done(block): when its soft values are there"""
        ahead, per = 4 if not self.two else 9, self.per
        self.open(there)
        ready = self.first + 6
        for r in range(ready):
            self.make_row(r)
        self.off = self.c.avatar_test_layout()
        for r in range(ready):
            self.follow(r)
        for r in range(HEADER + (blocks[-1] + 1) * BLOCK):
            b, k = divmod(r - HEADER, BLOCK)
            while ready < min(SYMBOLS, max(r + ahead + 1, self.first + 9 * per)):
                self.make_row(ready)
                self.follow(ready)
                ready += 1
            if b not in blocks or r % per:
                continue
            self.symbols(r, self.wide)
            if k + per == BLOCK:
                if b in narrow:
                    for again in range(r + per - BLOCK, r + per, per):
                        self.symbols(again, False)
                if done:
                    done(b)


def sent(c: ctypes.CDLL) -> np.ndarray:
    buf = np.zeros((4, 48, N), np.uint8)
    c.avatar_test_code(buf.ctypes.data_as(ctypes.c_void_p))
    return buf


# ports (1: the second one is silent, 3: the first), SNR, rms, offset, echo, its delay and Doppler, fade; the blocks that are done again; pairs to decode
CASES = {2: ((0, 9, 3000, 300, 0.5, 9, 200, 3, (1,), 3), (1, 12, 300, -200, 0.3, 9, 100, 6, (), 1), (2, 9, 3000, 200, 0.4, 12, 1000, -9, (2,), 1), (3, 12, 600, 0, 0, 0, 0, 0, (), 1)),
         3: ((0, 16, 600, -300, 0.3, 9, 100, 3, (), 2), (1, 20, 200, 100, 0.3, 9, 100, 6, (), 1), (2, 16, 6000, 100, 0.3, 9, 100, 3, (3,), 1)),
         4: ((0, 21, 900, 150, 0.2, 9, 100, 2, (3,), 2), (1, 25, 1500, 0, 0.2, 9, 100, 3, (), 1), (2, 22, 600, -100, 0.2, 9, 100, 2, (), 1))}
SILENT = ("one port", "two ports, the second silent", "two ports", "two ports, the first silent")


def made(c: ctypes.CDLL, mod: int, ports: int, snr: float, rms: float, offset: float, echo: float, delay: float, doppler: float, fade: float, seed: int) -> None:
    c.avatar_test_burst(mod, ports, snr, rms, offset, echo, delay, doppler, fade, seed)


def check(job: tuple) -> str:
    """A whole burst, bit for bit; then each block's first pairs through the decoder, to the bits that were sent"""
    mod, (ports, *how, narrow, pairs) = job
    c = c_code()
    f = Front(c, mod, ports > 0)
    made(c, mod, ports, *how, mod + 10 * ports)
    code, passes = sent(c), []

    def done(b: int) -> None:
        for p in range(pairs):
            got = f.pair(p)
            for w in (0, 1):
                assert got["fails"][w] == 0 and got["data"][w] == list(code[b][p + w * 4 * BITS[mod]][:N // 2]), (job, b, p, w, got["fails"])
            passes.append(got["passes"])

    f.burst(narrow=narrow, done=done)
    assert f.off == {0: 2, 1: 2, 2: 0, 3: 1}[ports], (job, f.off)
    return f"{MODS[mod]:5} {SILENT[ports]:28} {how[0]} dB: 50 symbols as in C{', a block over 3 symbols too' if narrow else ''}; {8 * pairs} words as sent, passes {passes}"


def check_odd(two: bool) -> str:
    """What no burst looks like: noise of all sizes, nothing, noise after a good beginning; and a burst whose header is empty"""
    c = c_code()
    f = Front(c, 4, two)
    buf = np.ctypeslib.as_array(ctypes.cast(c.avatar_test_air() + 4 * 4096, ctypes.POINTER(ctypes.c_int16)), (SYMBOLS, SYMBOL, 2))
    rnd = np.random.default_rng(1)
    noise = lambda rms: np.clip(rnd.normal(0, rms, (SYMBOL, 2)), -32768, 32767).astype(np.int16)
    # Levels are measured at the first block, so what is loud there makes the rest small, and the other way round
    for begin in (30000, 5, 600):
        for r in range(SYMBOLS):
            buf[r] = noise(begin if r < 6 else (3000, 30000, 0, 5, 60, 32767, 12000, 1000, 400, 1, 0, 0, 0, 8000)[r % 14])
        f.burst((0, 1), (1,), lambda b: f.pair(1))
    buf[:] = 0
    f.burst((0,), (), lambda b: f.pair(1))
    made(c, 4, 2 * two, 25, 600, 100, 0.3, 9, 100, 0, 5)
    buf[:2] = 0
    buf[6], buf[7] = noise(600), noise(600)
    f.burst((0,), (0,), lambda b: f.pair(1))
    return f"{'two ports' if two else 'one port':9} noise, silence, a hole and an empty header: as in C"


VECTORS = ROOT / "docs" / "avatar" / "vectors"
# Bits that the decoder may turn over in a vector: none but one in 64qam_1port, which is so near its border that our rounding decides, by the samples' scale.
# With the code's odd checks in another row it would be 96 in every word
BORDERLINE = {"64qam_1port": 1}


def records(raw: bytes) -> tuple[int, str, str]:
    """A block's bytes to its number, user bytes and video bytes: docs/avatar/PROTOCOL.md, 10.1"""
    parts = [raw[i:i + 288] for i in range(0, len(raw), 288)]
    assert all(p[:8] == parts[0][:8] and p[7] == 0x5A for p in parts), parts[0][:8].hex()
    video, user = int.from_bytes(parts[0][1:3], "big"), int.from_bytes(parts[0][3:7], "big") // 32
    data = b"".join(p[8:] for p in parts)
    return parts[0][0], data[:user].hex(), data[user:user + video].hex()


SCRAMBLER = [1] * 15
while len(SCRAMBLER) < 32767:
    SCRAMBLER.append(SCRAMBLER[-14] ^ SCRAMBLER[-15])


def descrambled(words: list[list[int]]) -> bytes:
    """PROTOCOL.md, 9"""
    bits = [b ^ SCRAMBLER[(5097 + k) % 32767] for k, b in enumerate(b for w in words for b in w)]
    return np.packbits(np.array(bits, np.uint8)).tobytes()


def check_vector(v: dict) -> str:
    """A burst that the document's author or the reference made: all of it through the C code, up to its first block through the simulator too"""
    c, name = c_code(), v["name"]
    mod = {b: m for m, b in MODS.items()}[v["modulation"]]
    two = v["layout"] != "one port"
    raw = np.frombuffer((VECTORS / v["file"]).read_bytes(), np.int8)
    assert len(raw) == 2 * (4096 + SYMBOLS * SYMBOL)
    want = {x["block"]: x for x in map(json.loads, (VECTORS / v["expected"]).read_text().splitlines())}
    first, corrected, count = min(want), 0, 8 * BITS[mod]
    # Not all of a burst is in every file: the header is empty in some, and there may be one block without a start signal
    power = np.square(raw[8192:].astype(np.int32)).reshape(SYMBOLS, -1).sum(1)
    on = np.flatnonzero(power > power.max() / 16)
    # The scale of test/avatar_iq_file.c -clean
    samples = np.rint(raw * (3200 / np.sqrt(power.max() / 2 / SYMBOL))).astype(np.int16)
    ctypes.memmove(c.avatar_test_air(), samples.tobytes(), samples.nbytes)
    there = (int(on[0]), int(on[-1]) + 1, bool(raw[:8192].any()))
    f, words, passes = Front(c, mod, two), [None] * count, []
    f.open(there)
    c.avatar_test_receive()
    for b, x in want.items():
        data, turned = ctypes.create_string_buffer(144 * count), ctypes.c_int()
        assert c.avatar_test_block(b, data, ctypes.byref(turned)) == count, (name, b)
        corrected += turned.value
        assert records(data.raw) == (x["seq"], x["user"], x["video"]), (name, b)

    def done(_: int) -> None:
        for p in range(count // 2):
            got = f.pair(p)
            assert got["fails"] == [0, 0], (name, p)
            words[p], words[p + count // 2] = got["data"]
            passes.append(got["passes"])

    f.burst((first,), (), done, there)
    assert records(descrambled(words)) == tuple(want[first][k] for k in ("seq", "user", "video")), name
    assert corrected <= BORDERLINE.get(name, 0), (name, corrected)
    return (f"{name}: {len(want)} block(s) in C, and the first in the simulator, give the bytes expected; {corrected} bits corrected in "
            f"{len(want) * count} words, passes in the simulator at most {max(passes)}")


def run(job: tuple) -> str:
    return job[0](job[1])


def verify(some: bool = False) -> None:
    qam = [v for v in json.loads((VECTORS / "manifest.json").read_text())["downlink"] if v["modulation"] in MODS.values()]
    assert len(qam) == 10
    missing = [name for name in KERNELS if name not in HOW]
    assert not missing, f"no order for {missing}: search"
    jobs = [(check, (mod, case)) for mod in CASES for case in CASES[mod]] + [(check_odd, False), (check_odd, True)] + [(check_vector, v) for v in qam]
    if some:                                        # one of each kind, for test/host-tests.sh: a minute and a half on four cores
        jobs = [(check, (2, CASES[2][2])), (check, (4, CASES[4][0])), (check_odd, True), (check_vector, next(v for v in qam if v["name"] == "ref_64qam"))]
    with ProcessPoolExecutor(4) as pool:
        for line in pool.map(run, jobs):
            print(line, flush=True)


def cost_of(job: tuple[int, int]) -> tuple:
    mod, ports = job
    c = c_code()
    f = Front(c, mod, ports > 0)
    made(c, mod, ports, 30, 600, 100, 0.3, 9, 100, 0, 5)
    f.burst()
    front = dict(f.took)
    for r in range(38, 50, f.per):                  # what a block costs that is done again
        f.symbols(r, False)
    again = sum(f.took.values()) - sum(front.values())
    was = dict(f.took)
    got = f.pair(0)
    return f.words, front, again, {k: f.took[k] - was.get(k, 0) for k in ("pair", "fetched")}, got["passes"]


def cost() -> None:
    budget = BURST_US * RATE
    print(f"a burst: {budget:.0f} packets at {RATE} a microsecond; a symbol on air: {SYMBOL_US * RATE:.0f}. The simulator's packets, without the chip's waits")
    jobs = [(mod, ports) for ports in (0, 2) for mod in MODS]
    with ProcessPoolExecutor(3) as pool:
        for (mod, ports), (words, took, again, pair, passes) in zip(jobs, pool.map(cost_of, jobs)):
            front, fetch, pairs = sum(took.values()), pair["pair"], 4 * 4 * BITS[mod]
            print(f"{MODS[mod]}, {'two ports' if ports else 'one port'}: program {2 * words} bytes. 50 symbols {front} ({front / 50:.0f} each, {100 * front / budget:.1f}% of a burst):",
                  " ".join(f"{k} {v}" for k, v in took.items()))
            left = budget - front - pairs * fetch
            print(f"    {pairs} pairs' soft values {pairs * fetch} ({fetch} each, {100 * pairs * fetch / budget:.1f}%); a pair's decoding {pair['fetched']} with {passes} passes;"
                  f" left for each pair's decoding {left / pairs:.0f}. A block's symbols again {again}")
    for kind in ("cells", "burst", "symbol", "pair", "rows", "planes"):
        print(kind)
        for k, name, at, size in M.parts:
            if k == kind and kind != "cells":
                print(f"    {at:#07x} {size:6} {name}")
    end = {mod: M.planes[0] + BITS[mod] // 2 * HALF * RB for mod in MODS}
    print("ends at", {MODS[m]: hex(v) for m, v in end.items()}, "of", hex(M.TOP))


def main() -> int:
    what = sys.argv[1:2]
    if what == ["search"]:
        with ProcessPoolExecutor(4) as pool:
            for name, how in zip(KERNELS, pool.map(best, KERNELS, [int((sys.argv[2:] or [200])[0])] * len(KERNELS))):
                print(f'    "{name}": {how},', flush=True)
    elif what == ["cost"]:
        cost()
    else:
        verify(what == ["some"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
