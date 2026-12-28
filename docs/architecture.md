# Architecture

A Walksnail Avatar receive mod in the making, from the fpvOS mod. Samples go from the radio to a receiver (`docs/avatar-rx.md`) or to a file
(`docs/walkiq.md`). `docs/link.md` describes the way they take. None of it has run on goggles. The receiver on Linux
is too slow for live video there, so the radio's DSP does its work once the signal is known.

## Parts

```text
AP (M7)   dsp/m7/ap_walksnail.c        USB to the goggles' Linux: read shared memory, tune, stream windows of the IQ ring (ap_stream.h),
                                       start the DSP and give it its jobs (ap_dsp.h, avatar_engine.h)
DSP       dsp/ceva/build_avatar_dsp.py  one antenna's samples from the ring to corrected code words in shared memory (docs/avatar/DSP.md)
L1C (M7)  dsp/m7/l1c_walksnail.c       tunes the RFIC, controls the gain by those windows, fills the IQ ring. Mailbox: include/fpvos_l1c_lite.h
Linux     service/walk_join.c          loads both, tunes, feeds the receiver, restores DJI's firmware; `record`, `decode`, `compare`
          service/walk_feed.c, _link.c reads USB in a thread; follows the bursts (walk_track.c), unpacks samples
          service/walk_record.c        windows to a file and back; tools/walkiq.py reads them on a PC
          include/walk_receiver.h      what a receiver implements: IQ or DSP results in, HEVC access units and OSD out
          service/walk_pipeline.c      those access units to the hardware decoder and the video plane
          service/fpvos_session.c      supervisor: one session at a time, restarts, stock restore
UI        preload/, channels.c         Select Aircraft row, OSD, recording, channel list
```

`walksnail_view replay FILE --fps=N` plays a recorded HEVC Annex-B file through the same pipeline
(`service/walk_receiver_file.c`); `test/walk_pipeline_test.c` does so on the host.

## Missing for a receiver

- More than one antenna on the DSP, and a second try for blocks in fast flight (`docs/avatar/DSP.md`).
- Any proof on goggles. `docs/link.md` and `docs/avatar/DSP.md` list what has to be asked of them.

## No transmit

- The L1C has no transmit code, no TX DAC bring-up, and its RFIC write function refuses a bank 0 TX enable.
- The AP and the Linux side pass three bridge commands only, none of which writes or sends: `walk_cmd_allowed()` in `include/walk_bridge.h`.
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
