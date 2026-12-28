# Architecture

The shell of a Walksnail Avatar receive mod, made from the fpvOS mod. It decodes nothing from the air yet. Its receiver is built in, but gets no samples: `docs/avatar-rx.md`.

## Parts

```text
AP (M7)   dsp/m7/ap_walksnail.c        USB to the goggles' Linux: read shared memory, tune. Nothing else.
L1C (M7)  dsp/m7/l1c_walksnail.c       tunes the RFIC, sets gains, fills the IQ ring. Mailbox: include/fpvos_l1c_lite.h
Linux     service/walk_join.c          loads both, tunes, feeds the receiver, restores DJI's firmware
          include/walk_receiver.h      what a receiver implements: IQ or DSP results in, HEVC access units and OSD out
          service/walk_pipeline.c      those access units to the hardware decoder and the video plane
          service/fpvos_session.c      supervisor: one session at a time, restarts, stock restore
UI        preload/, channels.c         Select Aircraft row, OSD, recording, channel list
```

`walksnail_view replay FILE --fps=N` plays a recorded HEVC Annex-B file through the same pipeline
(`service/walk_receiver_file.c`); `test/walk_pipeline_test.c` does so on the host.

## Missing for a receiver

- `service/avatar_receiver.c` is what `join` opens: it wants 22.4 MS/s on up to four antennas. Nothing calls its `push_iq` yet. It is the
  reference in plain C; whether the goggles' CPU could keep up with it was not measured, and the DSP is to do most of its work.
- No transport of IQ samples or DSP results at 22.4 MS/s from the radio to Linux. The L1C's interrupt-driven
  publisher of upstream only fits blocks of 15.36 MS/s and was removed.
- No CEVA DSP image. The toolchain stays in `dsp/ceva/sdk/`.
- The channel frequencies are upstream's, as placeholders.

## No transmit

- The L1C has no transmit code, no TX DAC bring-up, and its RFIC write function refuses a bank 0 TX enable.
- The AP and the Linux side pass two bridge commands only: `walk_cmd_allowed()` in `include/walk_bridge.h`.
- `test/walk_notx_test.py` scans every source that gets built. `test/walk_l1c_notx_test.c` runs the L1C against a
  fake register file, with every mailbox order, and checks what it wrote.

This is checked on a host. It has not been measured on the radio. After a session, DJI's own firmware is back in
the radio and behaves as it always does, which includes transmitting as an O4 receiver.

A Walksnail VTX stops sending video a few seconds after it last heard a beacon. A receive-only mod therefore gets
video only while something else sends that beacon.

## Beside the fpvOS mod

Own id, paths, lock and radio files, OSD socket, menu entry and aircraft row. A session does not start while
fpvOS holds its lock or has not given the radio back, and the radio guard leaves the radio alone while fpvOS
holds it. fpvOS does not look at Walksnail's lock: do not start it from its own menu while a Walksnail session runs.
The same holds for the Analog, OpenOFDM and Raven mods.
