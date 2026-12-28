# IQ recorder (a library, nothing feeds it yet)

Writes radio frames of raw I/Q to the SD card (`iq_rec.c`), with a reader for the PC (`iq_read.py`). Ported from
OpenOFDM, see `ATTRIBUTION.md`; the file format is in `FORMAT.md`. It only takes frames handed to `iq_rec_put()`: there
is no radio code in it, and nothing to transmit with.

State: nothing in this mod calls it and `mod.json` does not build it. Nothing carries I/Q at 22.4 MS/s from the radio to
Linux (`docs/architecture.md`), so no recording can be made on the goggles yet. Whether the card sustains the 44.8 MB/s
of one antenna is not known. It has only run on a PC: `test/lane-iqrecorder.sh`.
