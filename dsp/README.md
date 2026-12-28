# Sparrow2 (C5) firmware (`dsp/`)

Code that runs from RAM on the DJI Goggles 3 (`zv902`, fw `01.00.1600`) radio SoC. Both images are built by
tinkerglass's `build.images`.

- `m7/ap_walksnail.c` (`walksnail_ap.bin`, at most 160 KiB, AP ITCM `0x00000400`): runs in place of DJI's ap.img.
  Its own USB 3.0 (`m7/s2/s2_dwc3.h`) serves `CMD_RDSHM` and `CMD_TUNE_5G`.
- `m7/l1c_walksnail.c` and `m7/l1c/` (`walksnail_l1c_standalone.bin`, at most 64 KiB, L1C ITCM `0x71000000`):
  runs in place of DJI's l1c.img. Tuning, gains and rates of the RFIC (`rfic.c`), the receiver and the IQ ring
  (`rxdfe.c`). Orders come through a mailbox (`include/fpvos_l1c_lite.h`). No transmit code.
- `ceva/sdk/`: upstream's MIT CEVA-XC toolchain, kept for the DSP image of an Avatar receiver. Upstream's DSP
  programs were for Open8030 and are only in the history.
- `ceva/avatar_ldpc.py` (in C `include/avatar_ldpc.h`): the Avatar's code through the Open8030 decoder kernel. Its parity
  half is inverted, so the parity and data column copies swap. Run it for the check, with `cost` for figures. Not in an image yet.
- `ceva/avatar_front.py`: that decoder's soft values from a symbol's samples, as `service/avatar_rx.c` makes them with one antenna. Tables: `service/avatar_front.c`.
  Formats, memory and packets: `docs/avatar/DSP.md`. Run it for the check, with `cost` for figures. Not in an image yet.
