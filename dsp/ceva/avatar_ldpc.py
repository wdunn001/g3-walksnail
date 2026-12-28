#!/usr/bin/env python3
"""
The Walksnail Avatar's LDPC code on the CEVA-XC4500, with the decoder for the plain code as it is: 802.16e rate 1/2 with the checks of
block row 5 inverted is the plain code with the parity half inverted (include/avatar_ldpc.h says why).

words_kernel.py already copies a pair's columns into the decoder in two ways, one of which turns the bits over ("data", for Open8030's
data half). Here the two change places: the parity half is turned over, the data half is not. Fetch, check, pass and pack are the same code.

  avatar_ldpc.py              the check, against an encoder of its own and the C decoder
  avatar_ldpc.py cost [n]     passes and packets for n pairs of code words (default 24) at several noise levels, both codes

SPDX-License-Identifier: AGPL-3.0-or-later
"""
from __future__ import annotations

import ctypes
import random
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

import words_kernel as wk
from words_kernel import ca, ldpc

INVERTED_ROW = 5
CODE, N, K, PASSES = "r12", 2304, 1152, 12
# Which copy each half of the columns gets
HALVES = {"avatar": ("parity", "data"), "plain": ("parity", "parity"), "open8030": ("data", "parity")}
PAIRS_OF = {"QPSK": 8, "16QAM": 16, "64QAM": 24}        # a block's 16, 32 and 48 code words
AMPLITUDE, LIMIT = 40, 127
LEVELS = (1.5, 2.0, 2.5, 3.0, 4.0, 6.0)                 # Eb/N0, dB
WHERE = dict(keep=0x9000, info=0x200, chan=0x1000, consts=0x8100, decode=0x1BC00, cells=0x280, big=0x29000, more=0x4F000)


def emit_pair(a: ca.CevaAsm, w: wk.Where, base: list[list[int]], halves: tuple[str, str]) -> None:
    """One pair: the table is at r0, the cells in w.planes. w.fails, w.tries, and the data bits at w.result + 64."""
    wk.emit_fetch(a, "pair", w, w.raw)
    emit_decode(a, w, base, halves)


def emit_decode(a: ca.CevaAsm, w: wk.Where, base: list[list[int]], halves: tuple[str, str]) -> None:
    """The same with the soft values in w.raw already (avatar_front.py has its own way there)."""
    a.label("fetched")
    a.mov32_r(64, "s0")
    a.vxor("vi7", "vi7", "vi7")
    a.mov32_r(w.raw, 0)
    a.mov32_r(w.place.llr, 1)
    a.mov32_r(w.place.llr + ldpc.COL // 2, 2)
    a.mov32_r(ldpc.COL // 2, "s1")
    a.nop(3)
    for half, name in enumerate(halves):
        a.mov32_d(12, 13)
        a.nop(5)
        a.label(f"half{half}")
        wk.KERNELS[name][0](a, *wk.HOW[name], **wk.KERNELS[name][1])
        a.nop(2)
        for r in (1, 2):                # (for the step)
            a.vlddw(r, "vi0", mode="s1")
        a.sub_imm(13, 1, 13)
        a.nop(5)
        wk.if_zero(a, 13, f"half{half}_done")
        wk.jump(a, f"half{half}")
        a.label(f"half{half}_done")
    a.mov32_d(0, 3)
    a.nop(5)
    wk.store(a, 3, w.tries)

    a.label("again")
    a.call_label("check")
    a.nop(3)
    wk.store(a, 0, w.fails)
    a.label("checked")
    wk.if_zero(a, 0, "decoded")
    wk.load(a, w.tries, 3)
    a.nop(1)
    wk.if_zero(a, 3, "first")
    wk.load(a, w.most, 4)
    a.nop(1)
    a.sub(3, 4, 4)
    a.nop(5)
    wk.if_zero(a, 4, "decoded")
    wk.jump(a, "more")
    a.label("first")                    # nothing said yet
    a.vxor("vi0", "vi0", "vi0")
    a.mov32_r(w.place.said, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    wk.repeat(a, 88, "silent")
    for _ in range(ldpc.VECS - 1):
        a.vstdw("vi0", 1, mode="s0")
    a.label("silent")
    a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    a.label("more")
    wk.load(a, w.tries, 3)
    a.add_imm(3, 1, 3)
    a.nop(5)
    wk.store(a, 3, w.tries)
    a.mov32_r(w.tables[CODE], 6)
    a.mov32_d(len(base), ldpc.A_ROWS)
    a.vmovi(-ldpc.LESS[CODE], 1)
    a.nop(4)
    a.call_label("pass")
    a.nop(3)
    wk.jump(a, "again")
    a.label("decoded")
    a.mov32_r(w.result + 64, 1)
    a.nop(2)
    wk.emit_pack(a, CODE, base, w.place)


class Decoder:
    """The program for one code, in the simulator."""
    def __init__(self, code: str) -> None:
        import ceva_sim
        self.w, self.base = wk.Where(**WHERE), ldpc.base_matrices()[CODE]
        a = self.a = ca.CevaAsm(0x1000)
        a.vec_init(enable_stride=True, include_modg=True)
        a.sp_init_dmem()
        a.vlbf(1, "vps0")
        a.vlbf(3, "vmsn0")
        a.nop(3)
        a.label("begin")
        a.mov32_r(self.w.map, 0)
        a.nop(2)
        emit_pair(a, self.w, self.base, HALVES[code])
        a.nop(4)
        a.label("stop")
        a.nop(4)
        a.halt()
        ldpc.emit_check(a, "check", self.base, self.w.place)
        ldpc.emit_pass(a, "pass", self.w.place)
        _, words = a.finalize()
        s = self.sim = ceva_sim.CevaSim(words, base_addr=0x1000, strict_timing=True)
        s.load_bytes(self.w.decode, self.w.code_blob)
        for at, v in self.w.place.consts().items():
            s.write_u32(at, v)
        s.write_u32(self.w.most, PASSES)
        s.run(start_addr=0x1000, stop_at={a.labels["begin"]}, max_packets=1000)
        # Any order of the cells will do: the Avatar's goes into the table
        rnd, turn = random.Random(3), ldpc.frames(self.base)
        self.places = rnd.sample(range(N), N)
        order = [self.places[c * 96 + (i + turn[c]) % 96] for c in range(24) for i in range(96)]
        for g in range(0, N, 32):
            for j in range(16):
                s.write_u32(self.w.map + 2 * g + 4 * j, order[g + j] | order[g + 16 + j] << 16)

    def pair(self, soft: list[list[int]]) -> dict:
        """Two words' soft values, as received: their data bits, the checks that fail, before the first pass and at the end, passes, packets."""
        s, w, labels = self.sim, self.w, self.a.labels
        for i, at in enumerate(self.places):
            s.write_u32(w.planes + 4 * at, soft[0][i] & 0xFFFF | (soft[1][i] & 0xFFFF) << 16)
        marks, here = [s.pkt], labels["begin"]
        for stop in ("fetched", "again", "checked"):
            s.run(start_addr=here, stop_at={labels[stop]}, max_packets=s.pkt + 10 ** 6)
            here = labels[stop]
            marks.append(s.pkt)
        first = s.read_u32(w.fails)
        for stop in ("decoded", "stop"):
            s.run(start_addr=here, stop_at={labels[stop]}, max_packets=s.pkt + 10 ** 6)
            here = labels[stop]
            marks.append(s.pkt)
        halves = lambda v: [v & 0xFFFF, v >> 16]
        fetch, columns, check, passes, pack = (y - x for x, y in zip(marks, marks[1:]))
        return dict(data=wk.unpack([s.read_u32(w.result + 64 + 4 * i) for i in range(16 * wk.OUT_VECS[CODE])], CODE), first=halves(first),
                    fails=halves(s.read_u32(w.fails)), passes=s.read_u32(w.tries), packets=marks[-1] - marks[0],
                    parts=dict(fetch=fetch, columns=columns, check=check, passes=passes, pack=pack))


def encoder(base: list[list[int]], inverted: int | None):
    """Data bits to a code word whose checks are even, but odd in block row `inverted`: elimination with a column for the target."""
    rows = [sum(1 << (c * 96 + (i + v) % 96) for c, v in enumerate(r) if v >= 0) | (n == inverted) << N for n, r in enumerate(base) for i in range(96)]
    for j in range(K, N):
        p = next(i for i in range(j - K, K) if rows[i] >> j & 1)
        rows[j - K], rows[p] = rows[p], rows[j - K]
        for i in range(K):
            if i != j - K and rows[i] >> j & 1:
                rows[i] ^= rows[j - K]
    return lambda data: data | sum(((row & (data | 1 << N)).bit_count() & 1) << (K + i) for i, row in enumerate(rows))


def odd_checks(base: list[list[int]], word: int) -> list[int]:
    """How many checks of each block row are odd."""
    return [sum(sum(word >> (c * 96 + (i + v) % 96) & 1 for c, v in enumerate(r) if v >= 0) & 1 for i in range(96)) for r in base]


def fixed_words(base: list[list[int]]) -> list[int]:
    """For each block row: the word with data 0 that has just its checks odd, as the block columns that are all ones."""
    out = []
    for r in range(12):
        word = encoder(base, r)(0)
        cols = [word >> 96 * c & (1 << 96) - 1 for c in range(24)]
        assert all(v in (0, (1 << 96) - 1) for v in cols), r
        out.append(sum(1 << c for c, v in enumerate(cols) if v))
    return out


def tone_of(bits: int, u: int) -> tuple[int, int, int]:
    """Where the Avatar sends bit u of a block: symbol, data carrier, bit of the tone (docs/avatar/PROTOCOL.md, section 7)."""
    n = 5185 * (u // bits) % 18432
    return n // 1536, 1535 - n % 1536, bits - 1 - u % bits


def check_pairs() -> None:
    """kernel_cells() puts a value and the one six symbols on into a word. That is the same bit of the code word half a block on here too."""
    for bits in (2, 4, 6):
        half = 4 * bits * N
        for u in range(half):
            (s, c, b), (s2, c2, b2) = tone_of(bits, u), tone_of(bits, u + half)
            assert (s2, c2, b2) == ((s + 6) % 12, c, b), (bits, u)


def received(rnd: random.Random, word: int, db: float) -> list[int]:
    sigma = 10 ** (-db / 20)            # rate 1/2
    return [max(-LIMIT, min(LIMIT, round(AMPLITUDE * ((-1 if word >> i & 1 else 1) + rnd.gauss(0, sigma))))) for i in range(N)]


def level(job: tuple[str, float, int]) -> list[tuple]:
    """(passes, packets, words lost, parts) of every pair; each is held against the words sent and the C decoder."""
    code, db, pairs = job
    d = Decoder(code)
    encode = encoder(d.base, INVERTED_ROW if code == "avatar" else None)
    rnd, out = random.Random(f"{code} {db}"), []
    with tempfile.TemporaryDirectory() as tmp:
        lib = wk.c_code(tmp)
    for _ in range(pairs):
        sent = [encode(rnd.getrandbits(K)) for _ in range(2)]
        assert all(odd_checks(d.base, v) == [96 * (code == "avatar" and r == INVERTED_ROW) for r in range(12)] for v in sent)
        soft = [received(rnd, v, db) for v in sent]
        got, lost = d.pair(soft), 0
        for k in (0, 1):
            plain = (ctypes.c_int16 * N)(*[-v if code == "avatar" and i >= K else v for i, v in enumerate(soft[k])])
            bits, n = (ctypes.c_uint8 * N)(), got["passes"]
            if n:
                lib.ar8030_ldpc_decode_word_at(wk.CODES[CODE], plain, None, n, bits, None)
            else:
                bits[:] = [v < 0 for v in plain]
            left = lib.ar8030_ldpc_syndrome_at(wk.CODES[CODE], bits, None, None)
            assert left == got["fails"][k], (job, left, got["fails"])
            right = got["data"][k] == [sent[k] >> i & 1 for i in range(K)]
            assert right or left, (job, "wrong, but every check is right")
            assert left or list(bits[:K]) == got["data"][k]
            lost += left != 0
        out.append((got["passes"], got["packets"], lost, got["parts"], got["first"]))
    return out


def verify() -> None:
    base = ldpc.base_matrices()[CODE]
    print("block columns that are all ones in the fixed word, by inverted block row:", *(f"{r}:{v:#x}" for r, v in enumerate(fixed_words(base))))
    assert fixed_words(base)[INVERTED_ROW] == 0xFFF000
    check_pairs()
    print("code words w and w + half a block lie six symbols apart at QPSK, 16-QAM and 64-QAM, as the pairs' cells want it")
    for db, pairs in ((8.0, 1), (3.0, 2), (2.0, 2)):
        r = level(("avatar", db, pairs))
        assert not sum(x[2] for x in r)
        print(f"avatar, Eb/N0 {db} dB: {2 * pairs} words right, as in C; passes {[x[0] for x in r]}, packets {[x[1] for x in r]}")
    # Without the flips the 96 checks stay odd
    d, rnd = Decoder("plain"), random.Random(1)
    got = d.pair([received(rnd, encoder(base, INVERTED_ROW)(rnd.getrandbits(K)), 60.0) for _ in range(2)])
    assert got["first"] == [96, 96] and all(got["fails"]), got["fails"]
    print(f"the same without the flips: {got['first']} checks fail at first, {got['fails']} after {got['passes']} passes")


def cost(pairs: int) -> None:
    jobs = [(code, db, pairs) for db in LEVELS for code in ("plain", "avatar")]
    with ProcessPoolExecutor(4) as pool:
        for (code, db, _), r in zip(jobs, pool.map(level, jobs)):
            p = [x[0] for x in r]
            blocks = {name: sum(x[1] for x in r[:n]) for name, n in PAIRS_OF.items() if n <= pairs}
            print(f"{db} dB {code:6}: passes a pair {sum(p) / len(p):.2f}, most {max(p)}, words lost {sum(x[2] for x in r)} of {2 * pairs}; packets a block {blocks}")
    parts = r[0][3]
    print("a pair:", {k: v for k, v in parts.items() if k != "passes"}, "a pass with its check", parts["passes"] / r[0][0] if r[0][0] else "-")


if __name__ == "__main__":
    if sys.argv[1:2] == ["cost"]:
        cost(int(sys.argv[2]) if len(sys.argv) > 2 else max(PAIRS_OF.values()))
    else:
        verify()
