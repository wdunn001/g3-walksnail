# What the DSP simulator does not model

`dsp/ceva/sdk/ceva_sim.py` runs part of what `ceva_asm.py` can encode. What it does not know stops it with `SimError`,
except where said below. This list was checked against the simulator on 2026-12-28 and is not complete.

## Stops the simulator

- `SC.mov modp` / `modpb`
- `VA.vsqacx`, `VB.vclr`, `VB.vaddint`, `VA.vmpy{8op}` (`enc_va_vmpy_vi1_vi2_vi4`)
- the 3-cell `cmp.eq` (`enc_cmp_eq_imm5`); the 2-cell one runs
- unsigned `VB.vmin` / `vmax` (`,u`); the signed forms run

## Runs, but does less than the hardware

- `push lr` / `pop lr` are skipped. `ret` uses a return stack of the simulator's own, and on an empty one it halts.
- `dint`, `eint`, `set imask`, `rst ipendt`: no interrupt is ever delivered.
- `vsatmod` is kept and nothing reads it.
- There is no DMA: `dsp_container.py` only reads and writes the file layout.

## Stricter than the hardware

- A read before the value is there raises `TimingHazard` (or is collected with `collect_hazards`); hardware gives old or
  zero data.
- Some bundles that hardware accepts and then computes wrongly raise `SimError`, for example `VB || LS1.ld2dw`.

## What the tests show

`test/dsp_toolchain_test.py` (run by `test/lane-dsptests.sh`) checks that what the encoder emits disassembles to the
expected text, not that the hardware does it. Seven `enc_*` helpers are not in it: `enc_modg_nosat`, `enc_vb_mode_init`,
`enc_mod_init`, `enc_cmp_eq_zero`, `enc_sp_init_dmem`, `enc_va_vsqax`, `enc_vliw_hdr`.
