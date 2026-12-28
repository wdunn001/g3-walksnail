# Avatar test vectors

All signals here are **calculated**. None was received on air, and none contains anything recorded from the owner's devices.
`manifest.json` lists every file with its origin, what confirmed it and its SHA-256.

## Files

* `*.cs8`: signed 8-bit I, Q. Downlink: 22.4 MS/s, 119,296 samples a burst (4096 start signal, 50 symbols), burst body centred on 0 Hz, start signal 21.875 kHz above it.
* `*.jsonl`: expected output, one line per block: `burst`, `block`, `ok`, `seq`, `user` and `video` (hex).
* `beacons.cs8`, `beacons.txt`: 40 uplink beacons at 5.6 MS/s, 5247 samples each, and their 36 message bytes.

Blanked with zeros: header symbols 0 and 1 of every downlink burst, samples 0..766 of every beacon. Upstream has these only as recorded tables.
Samples 767..1214 of the beacons still come from upstream's table; they are the first training copy, which has a rule.
`ref_qpsk`, `ref_16qam` and `ref_64qam` hold only block 1; the rest of the burst is zero.

| Vector | Signal made by | Expected output from | Confirmed by |
|---|---|---|---|
| `qpsk_1port`, `qpsk_2port`, `16qam_*`, `64qam_*` | `avatar_model.py`, from the rules in PROTOCOL.md | input of the encoder | reference `decode_file` reads all blocks with the same bytes |
| `bpsk1_2port_both`, `bpsk2_2port_both` | `avatar_model.py` | input of the encoder | reference `reply_file` reads the same IDs |
| `qpsk_2port_both` | `avatar_model.py` | input of the encoder | nothing: the reference cannot read video with both ports on |
| `ref_qpsk`, `ref_16qam`, `ref_64qam` | reference block generator (in `weak_check`), one echo | input of that generator | reference `decode_file` reads the same bytes |
| `ref_link`, `ref_link2`, `ref_bind`, `ref_bind2` | reference `stream_test -iq` | `avatar_model.py` | reference `reply_file` reads the same IDs |
| `ref_video` (two bursts of BPSK video) | reference `stream_test -iq video` with an ffmpeg test picture | `avatar_model.py` | every 576-byte block is in the reference's record dump |
| `beacons` | reference `beacon_iq` | message bytes of the reference | `beacon_model.py`: all parity checks hold |

`ref_*` and `beacons` are the independent ones: signals from the reference's generators, read by rules written here. The files without `ref_` are made by
our own model, so on their own they show only that a decoder agrees with PROTOCOL.md. They are needed for full bursts, the one-port layout with QAM, and both ports.
`ref_bind` and `ref_bind2` have the same expected output: the same message in the two layouts.

## What they can and cannot show

They can show that a decoder has the numerology, pilots, both layouts, carrier signs, interleaver, code, scrambler and record format right.
They cannot show:

* that the reference itself is right about real VTX signals. An error shared by the reference and these rules stays hidden. Only a recording of the owner's VTX can settle that.
* reception with noise, fading, echoes, frequency offset or gain control. `check_decoder.py --snr --cfo` adds noise and offset; the rest needs recordings.
* finding the burst in time when header or start signal differ from the calculated ones.
* header bits, order of repeated blocks, 64QAM rate 2/3, 10 and 40 MHz.
* that a VTX would accept a beacon. The blanked part is missing, and nothing was transmitted.
* H.265 decoding: video in the QAM vectors is random bytes, and `ref_video` holds a middle part of a stream without parameter sets.

## Making them again

`../make_vectors.sh AVATAR_OPENRF_DIR TOOL_DIR WORK_DIR` on the lab host. Used here: AVATAR-OPENRF 83b0b2e, `g3-build` image (Debian 12, g++ 12) plus
`libx265-dev libfftw3-dev ffmpeg`. The reference tools were compiled unchanged with `-std=c++20 -O3 -ffast-math -fno-finite-math-only -march=x86-64-v3 -pthread`.
Two wrappers of a few lines are not kept here: `beacon_msg` prints what the reference's message function returns for the arguments of `beacon_iq`;
`qam_dump TABLES M OUT` includes `weak_check.cpp`, calls its block generator and writes the samples and the bytes that went in.
`stream_test` runs in real time, so the bytes of `ref_*` differ from run to run. The script checks each file against the reference tools before it writes the manifest.
Only the person allowed to handle the GPL project should run it. Everyone else needs only the files.

## Checking a decoder

A pass means agreement with calculated signals, not with a real VTX. The checker prints for each vector whether the signal is our `own` or from the `reference`.
Every candidate is also given pure noise and fails if it still reports blocks, so printing the stored answer does not pass. The live reference test in
`test_vectors.py` is skipped, and says so, unless `AVATAR_REF="decode_file tables.bin"` is set.

    python3 ../check_decoder.py --candidate 'my_decoder {iq}'                                        # against the stored output
    python3 ../check_decoder.py --candidate 'my_decoder {iq}' --reference decode_file tables.bin --snr 14 8     # against the reference, on the same noisy samples
    python3 ../test_vectors.py                                                                       # tests of vectors, models and checker

`avatar_model.py` and `beacon_model.py` test the document. Their author has read the GPL project, so write receiver code from PROTOCOL.md, not from them.
