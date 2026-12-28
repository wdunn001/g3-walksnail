#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Lane dsp tests: encoder/disassembler round-trips, simulator, container I/O."""
from __future__ import annotations

import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDK = ROOT / "dsp" / "ceva" / "sdk"
sys.path.insert(0, str(SDK))

import ceva_asm as asm  # noqa: E402
import ceva_sim as sim  # noqa: E402
import dsp_container as dc  # noqa: E402

PC = 0x00001000


def _fail(msg: str) -> None:
    raise AssertionError(msg)


def assert_words_decode(words: list[int], *needles: str, pc: int = PC) -> str:
    """Standalone instruction must fully decode; packet length must match."""
    n = len(words)
    plen = asm.packet_word_len(words, 0)
    if plen != n:
        _fail(f"packet_word_len={plen} != len(words)={n} for {words!r}")
    mnem, step = asm.decode_one(words, 0, pc)
    if step != n:
        _fail(f"decode step={step} != {n}: {mnem!r}")
    if mnem.strip().startswith(".hword"):
        _fail(f"undecoded instruction: {words!r} -> {mnem!r}")
    text = mnem.strip().lower()
    for nd in needles:
        if nd.lower() not in text:
            _fail(f"needle {nd!r} not in {mnem!r} (words={words!r})")
    return mnem


def assert_disasm_line(words: list[int]) -> None:
  i = 0
  while i < len(words):
    step = asm.decode_one(words, i, PC + i * 2)[1]
    assert step > 0
    i += step


# ---- Assembler round-trip fixtures (every enc_* entry point) ---------------

def test_encoder_roundtrips() -> None:
    cases: list[tuple[str, list[int], tuple[str, ...]]] = [
        ("nop", asm.enc_nop(), ("nop",)),
        ("halt", asm.enc_halt(), ("halt",)),
        ("ret", asm.enc_ret(), ("ret",)),
        ("modg", asm.enc_mov_modg(0x001B), ("modg",)),
        ("sc_lbf_vux", asm.enc_sc_lbf(1, "vux"), ("sc.lbf", "vux")),
        ("vlbf_vps0", asm.enc_vlbf(8, "vps0"), ("vlbf", "vps0")),
        ("mov12", asm.enc_mov12_r(0xABC, "r3"), ("mov", "r3")),
        ("mov32_r", asm.enc_mov32_r(0xDEADBEEF, "s2"), ("mov", "s2")),
        ("mov32_d_u", asm.enc_mov32_d(0x80000001, 2, unsigned=True), ("mov{u}", "a2")),
        ("mov32_d_s", asm.enc_mov32_d(0x80000001, 2, unsigned=False), ("mov", "a2")),
        ("ldw_short", asm.enc_ldw_short(1, 4, post_inc=True), ("ls0.ld", "a4")),
        ("ldw_ls0", asm.enc_ldw(2, 5, post_inc=True, unsigned=False), ("ld", "a5")),
        ("ldw_ls1_u", asm.enc_ldw(3, 6, unit=1, unsigned=True), ("ls1.ld", "a6")),
        ("stw_a", asm.enc_stw(7, 0, post_inc=True), ("ls0.st", "a7")),
        ("stw_2cell", asm.enc_stw_2cell(8, 1, unit=1), ("ls1.st", "a8")),
        ("ld2dw", asm.enc_ld2dw(4, 2, mode="s1", unit=1), ("ld{2dw}", "s1")),
        ("st2dw", asm.enc_st2dw(0, 5, mode="dec"), ("st{2dw}",)),
        ("stw_r", asm.enc_stw_r(3, 2, post_inc=True), ("st", "r3")),
        ("stw_g", asm.enc_stw_g(5, 1), ("st", "g5")),
        ("stw_pred", asm.enc_stw_pred(9, 4, "prg2"), ("st", "prg2")),
        ("mov_r_r", asm.enc_mov_r_r(8, 2), ("sc.mov", "g0", "r2")),
        ("mov_a_r", asm.enc_mov_d_to_r(10, 5), ("sc.mov", "a5", "g2")),
        ("mov_a_sc", asm.enc_mov_a_to_sc(2, "sp"), ("sc.mov", "a2", "sp")),
        ("mov_a_a", asm.enc_mov_a_to_a(3, 1), ("s.mov", "a1", "a3")),
        ("add_m0", asm.enc_add(1, 2, 3), ("m0.add",)),
        ("sub_m1", asm.enc_sub(4, 5, 6, unit=1), ("m1.sub",)),
        ("add_imm", asm.enc_add_imm(0, 42, 7), ("m0.add", "#")),
        ("sub_imm", asm.enc_sub_imm(1, 200, 2), ("m0.sub",)),
        ("mac", asm.enc_mac(0, False, 11, True, 12, unit=1), ("m1.mac",)),
        ("mpy", asm.enc_mpy(2, True, 3, False, 4), ("m0.mpy",)),
        ("mpy2b", asm.enc_mpy2b(0, False, 11, False, 13), ("mpy{2b}",)),
        ("abs", asm.enc_abs(5, 6), ("m0.abs",)),
        ("neg", asm.enc_neg(7, 8), ("m0.neg",)),
        ("and", asm.enc_and(1, 2), ("s.and",)),
        ("or", asm.enc_or(3, 4), ("s.or",)),
        ("xor", asm.enc_xor(5, 6), ("s.xor",)),
        ("shift_1c", asm.enc_shift(2, -3, 2, logical=True), ("s.shift", "lg")),
        ("shift_2c", asm.enc_shift(1, 40, 3, force_2cell=True), ("s.shift",)),
        ("adds_1c", asm.enc_adds_r(1, 5, 2), ("sc.adds",)),
        ("adds_2c", asm.enc_adds_r(9, 40, 10, force_2cell=True), ("sc.adds",)),
        ("cmpzs", asm.enc_cmpzs(3, "prs1", neq=True), ("cmpzs", "neq", "prs1")),
        ("tsts", asm.enc_tsts_bit(1, 29), ("tsts",)),
        ("cmp_eq4", asm.enc_cmp_eq_imm4(4, 7, pr=2), ("cmp.eq", "pr2")),
        ("cmp_eq5", asm.enc_cmp_eq_imm5(3, 41, pr=1), ("cmp.eq",)),
        ("mov_lci0", asm.enc_sq_mov_lci0(2), ("sq.mov", "lci0")),
        ("bkrep", asm.enc_sq_bkrep(20), ("sq.bkrep",)),
        ("modlci", asm.enc_sq_modlci(), ("sq.modlci",)),
        ("dint", asm.enc_dint(), ("sq.dint",)),
        ("eint", asm.enc_eint(), ("sq.eint",)),
        ("set_imask", asm.enc_set_imask(0x2A), ("sq.set", "imask")),
        ("rst_ipendt", asm.enc_rst_ipendt(0x05), ("sq.rst", "ipendt")),
        ("mov_modp", asm.enc_mov_modp(), ("modp",)),
        ("mov_modpb", asm.enc_mov_modpb(), ("modpb",)),
        ("cpm_out", asm.enc_cpm_out("r4", 2), ("sc.out",)),
        ("cpm_in", asm.enc_cpm_in(1, "g3"), ("sc.in",)),
        ("br32", asm.enc_br32(64, cc="pr0"), ("sq.br",)),
        ("br_abs", asm.enc_br_abs(0x00002000, cc=0x1F), ("sq.br",)),
        ("call_abs", asm.enc_call_abs(0x00003000), ("sq.call",)),
        ("br_self", asm.enc_br_self_short(), ("sq.brr",)),
        ("vlddw", asm.enc_vlddw(0, "vi2", mode="s0"), ("vlddw", "vi2")),
        ("vlddw_imm", asm.enc_vlddw(1, "vi1", imm=0x40), ("vlddw", "+0x40")),
        ("vlddw_vu", asm.enc_vlddw(0, "vi3", mode="s1", vu=1, unit=1), ("vu1",)),
        ("vlddw_vo", asm.enc_vlddw(0, "vo1", mode="s0"), ("vo1",)),
        ("vstdw", asm.enc_vstdw("vi5", 3, mode="s2"), ("vstdw", "vi5", "+s2")),
        ("vstdw_vo_ext", asm.enc_vstdw("vo2", 1, mode="s1"), ("vstdw", "vo2")),
        ("vstdw_concat", asm.enc_vstdw("vi0", 0, mode="s0", concat=True), ("concat",)),
        ("vb_vadd16", asm.enc_vb_alu("vadd16", "vi0", "vi1", "vi2"), ("vadd16",)),
        ("vb_vxor_hi", asm.enc_vb_alu("vxor", "vi3", "vi9", "vi4"), ("vxor", "vi9")),
        ("vb_minmax", asm.enc_vb_minmax("vmin16", "vi1", "vi2", "vi3"), ("vmin16",)),
        ("va_add16", asm.enc_va_add16("vi0", "vi1", "vi2"), ("va.vadd16",)),
        ("va_vadd16_sub", asm.enc_va_add16("vi2", "vi3", "vi4", minus=True), ("va.vsub16",)),
        ("vshiftw", asm.enc_vb_vshiftw("vi0", 1, "vi1", logical=True), ("vshiftw", "lg")),
        ("vshift", asm.enc_vb_vshift("vi2", 0, "vi3"), ("vshift",)),
        ("vfill", asm.enc_vb_vfill(2, "vi5"), ("vfill",)),
        ("vmovi", asm.enc_vb_vmovi(-5, 1), ("vmovi",)),
        ("vmova_vc", asm.enc_vb_vmova_a0_vc0(), ("vmova", "vc0")),
        ("vmova_vu0", asm.enc_vb_vmova_vu(0), ("vu0",)),
        ("vmpyxp", asm.enc_va_vmpyxp("vi1", "vi2", "vi4"), ("vmpyxp",)),
        ("vmpyxp_conj", asm.enc_va_vmpyxp_conj("vi1", "vi2", "vi4"), ("conj",)),
        ("vaddsub16", asm.enc_vb_vaddsub16("vi0", "vi1", "vi2", "vi3"), ("vaddsub16",)),
        ("vswasw", asm.enc_vb_vswasw("vi0", "vi1", "vi2", "vi3"), ("vswasw",)),
        ("vtransdw", asm.enc_vb_vtransdw("vi0", "vi1", "vi2", "vi3", 2, "vi4", "vi5", off4=1), ("vtransdw",)),
        ("vsqacx", asm.enc_va_vsqacx("vi2", "vo1"), ("vsqacx",)),
        ("vclr", asm.enc_vb_vclr("vo2"), ("vclr",)),
        ("vaddint", asm.enc_vb_vaddint("vi6"), ("vaddint",)),
        ("vm_vxor", asm.enc_vm_vxor("vo0", "vo1", "vi3"), ("vm.vxor",)),
        ("vm_vxor_compact", asm.enc_vm_vxor("vo2", "vo3", "vi0"), ("vm.vxor", "vi0")),
        ("vabs16", asm.enc_va_vabs16("vi1", "vi7"), ("vabs16",)),
        ("va_vmpy", asm.enc_va_vmpy_vi1_vi2_vi4(), ("va.vmpy",)),
    ]
    for _name, words, needles in cases:
        assert_words_decode(words, *needles, pc=PC)

    # Parallel bit preserved in decode prefix
    par = asm.enc_add(0, 1, 2, parallel=True)
    mnem = assert_words_decode(par, "m0.add")
    if "||" not in mnem:
        _fail(f"parallel add missing || in {mnem!r}")


def test_swizzle_and_packet_walk() -> None:
    words = asm.enc_vec_init(enable_stride=True, include_modg=True) + asm.enc_nop() * 4
    blob = asm.swizzle_128(words, pad_word=0x3CA0)
    back = asm.unswizzle_128(blob)
    assert asm.swizzle_128(back) == blob
    assert_disasm_line(words)
    i = 0
    while i < len(words):
        ln = asm.packet_word_len(words, i)
        assert ln > 0
        i += ln


def test_vliw_bundle_roundtrip() -> None:
    pkt = asm.bundle_vliw(
        [asm.enc_vlddw(0, "vi0", mode="s0", unit=0), asm.enc_vlddw(1, "vi1", mode="s0", unit=1)],
        pc=0x1000,
    )
    assert asm.packet_word_len(pkt, 0) == len(pkt)
    # decode_one gives one instruction of the packet at a time
    i, parts = 0, []
    while i < len(pkt):
        mnem, step = asm.decode_one(pkt, i, PC + i * 2)
        parts.append(mnem.strip().lower())
        i += step
    assert i == len(pkt) and len(parts) == 2, parts
    assert parts[0].startswith("||") and "ls0.vlddw" in parts[0] and "vi0" in parts[0], parts  # ||: the next one too
    assert not parts[1].startswith("||") and "ls1.vlddw" in parts[1] and "vi1" in parts[1], parts


def test_ceva_asm_macro_loop() -> None:
    a = asm.CevaAsm(0x1000)
    a.mov_lci0(1)
    a.bkrep("L")
    a.nop(2)
    a.label("L")
    a.add(1, 2, 1)
    a.nop(2)
    blob, words = a.finalize(align_bytes=16)
    assert asm.swizzle_128(words) == blob
    dis = "\n".join(asm.disasm_words(words, 0x1000))
    assert "SQ.bkrep" in dis


def test_vstdw_stride_modes_decode() -> None:
    """Regression: the 3-cell LS0.vstdw lost the stride register: +s1 and +s3 did not decode at all, +s2 printed none."""
    for reg in ("vi5", "vo2"):
        for mode in ("none", "s0", "s1", "s2", "s3"):
            w = asm.enc_vstdw(reg, 4, mode=mode)
            assert len(w) == 3
            text = assert_words_decode(w, "vstdw", reg)
            assert text.endswith("(r4)" + ("" if mode == "none" else "+" + mode)), (mode, text)


# ---- Simulator behaviour -----------------------------------------------------

def test_sim_modg_and_scalar_alu() -> None:
    a = asm.CevaAsm(0x1000)
    a.mov32_r(0x40, "r0")
    a.mov32_d(0xCAFEBABE, 1, unsigned=True)
    a.nop(3)
    a.stw(1, 0, post_inc=True)
    a.modg_nosat()
    a.mov32_d(0xCAFEBABE, 1, unsigned=True)
    a.nop(3)
    a.stw(1, 0, post_inc=True)
    a.mov32_d(0xFFFFFFFF, 2)
    a.mov32_d(0x7FFFFFFF, 3)
    a.nop(4)
    a.add(2, 3, 4)  # -1 + 0x7FFFFFFF: the carry out of bit 31 is dropped
    a.nop(4)
    a.stw(4, 0, post_inc=True)
    a.mov32_d(-8, 5)
    a.nop(4)
    a.abs(5, 6)
    a.nop(4)
    a.stw(6, 0, post_inc=True)
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    s = sim.CevaSim(ws, base_addr=0x1000)
    s.run()
    assert s.read_u32(0x40) == 0x7FFFFFFF
    assert s.read_u32(0x44) == 0xCAFEBABE
    assert s.read_u32(0x48) == 0x7FFFFFFE
    assert s.read_u32(0x4C) == 8


def test_sim_vliw_parallel_same_cycle() -> None:
    a = asm.CevaAsm(0x1000)
    a.modg_nosat()
    a.mov32_r(0x100, "r0")
    a.mov32_r(0x200, "r1")
    a.mov32_d(11, 0)
    a.mov32_d(22, 1)
    a.nop(3)
    a.pkt(asm.enc_ldw(0, 0, post_inc=False), asm.enc_ldw(1, 1, unit=1))
    a.nop(4)
    a.stw(0, 0, post_inc=True)
    a.stw(1, 1, post_inc=True)
    a.halt()
    _, ws = a.finalize(16)
    dmem = {0x100: 0xAA, 0x200: 0xBB}
    s = sim.CevaSim(ws, base_addr=0x1000, dmem=dmem)
    s.run()
    assert s.a[0] == 0xAA and s.a[1] == 0xBB
    assert s.read_u32(0x100) == 0xAA


def test_sim_vector_minmax() -> None:
    words = (
        asm.enc_vec_init(False, True)
        + asm.enc_vlbf(1, "vps0")
        + asm.enc_nop() * 2
        + asm.enc_vb_minmax("vmax32", "vi0", "vi1", "vi2")
        + asm.enc_nop() * 3
        + asm.enc_vstdw("vi2", 0)
        + asm.enc_halt()
    )
    s = sim.CevaSim(words, base_addr=PC)
    s.vreg[0] = [0x80000000] * 16
    s.vreg[1] = [0x7FFFFFFF] * 16
    s.run(max_packets=500)
    assert all(v == 0x7FFFFFFF for v in s.vreg[2])


def test_sim_modlci_updates_lci0() -> None:
    words = asm.enc_sq_modlci() + asm.enc_halt()
    s = sim.CevaSim(words, base_addr=PC)
    s.lci0 = 5
    s.run()
    assert s.lci0 == 11  # 2*5+1


def test_sim_timing_hazard_collection() -> None:
    words = asm.enc_vb_alu("vadd32", "vi0", "vi1", "vi2") + asm.enc_nop() + asm.enc_vb_alu("vadd32", "vi2", "vi1", "vi3") + asm.enc_halt()
    s = sim.CevaSim(words, base_addr=PC, collect_hazards=True)
    s.run()
    assert any(h.reg == "v2" for h in s.hazards)


def test_sim_cpm_in() -> None:
    words = (
        asm.enc_mov12_r(7, "r1")
        + asm.enc_mov12_r(0x42, "r2")
        + asm.enc_nop() * 3
        + asm.enc_cpm_out("r2", 1)  # the address is in r1
        + asm.enc_nop() * 3
        + asm.enc_cpm_in(1, "r3")
        + asm.enc_halt()
    )
    s = sim.CevaSim(words, base_addr=PC, cpm_regs={7: 0x12345678})
    s.run()
    assert s.sc[3] == 0x42 and s.cpm[7] == 0x42


# ---- Container parse/pack/errors ---------------------------------------------

def test_container_roundtrip_and_errors() -> None:
    sec_a = (1, 0x000002D0, b"\x00" * 32 + asm.swizzle_128(asm.enc_halt(), pad_word=0x3CA0))
    sec_b = (2, 0x00010000, struct.pack("<4I", 1, 2, 3, 4))
    blob = dc.pack_container([sec_a, sec_b])
    secs, end = dc.parse_container(blob)
    assert len(secs) == 2
    assert end + dc.HDR_SIZE == len(blob)
    rebuilt = dc.pack_container([(s.sec_type, s.dst_addr, s.payload) for s in secs])
    assert rebuilt == blob

    bad_type = struct.pack(dc.HDR_FMT, 3, 4, 0, 0, 0, 0, 0, 0)
    try:
        dc.parse_container(bad_type + b"\x00" * dc.HDR_SIZE)
        _fail("expected bad type")
    except ValueError as e:
        assert "type" in str(e).lower()

    bad_rsv = struct.pack(dc.HDR_FMT, 1, 0, 0x1000, 1, 0, 0, 0, 0)
    try:
        dc.parse_container(bad_rsv + b"\x00" * dc.HDR_SIZE)
        _fail("expected reserved words error")
    except ValueError as e:
        assert "reserved" in str(e).lower()

    trunc = struct.pack(dc.HDR_FMT, 1, 100, 0, 0, 0, 0, 0, 0)  # no payload
    try:
        dc.parse_container(trunc)
        _fail("expected truncation")
    except ValueError as e:
        assert "truncated" in str(e).lower()

    try:
        dc.parse_container(b"\x00" * 16)
        _fail("expected missing terminator")
    except ValueError as e:
        assert "terminator" in str(e).lower()


def test_bundle_vliw_rejects_unsafe() -> None:
    bad = [
        asm.enc_vb_alu("vadd16", "vi0", "vi9", "vi1"),  # vb, the second operand, is the one with bit 3 in the tail
        asm.enc_vlddw(0, "vi2", mode="none", unit=1),
    ]
    try:
        asm.bundle_vliw(bad, pc=0x1000)
        _fail("expected vb>=8 || LS1 vlddw conflict")
    except ValueError as e:
        assert "vb >= 8" in str(e), e


def main() -> int:
    test_encoder_roundtrips()
    test_swizzle_and_packet_walk()
    test_vliw_bundle_roundtrip()
    test_ceva_asm_macro_loop()
    test_vstdw_stride_modes_decode()
    test_sim_modg_and_scalar_alu()
    test_sim_vliw_parallel_same_cycle()
    test_sim_vector_minmax()
    test_sim_modlci_updates_lci0()
    test_sim_timing_hazard_collection()
    test_sim_cpm_in()
    test_container_roundtrip_and_errors()
    test_bundle_vliw_rejects_unsafe()
    print("[ok] dsp_toolchain_test.py PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())