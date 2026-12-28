# Recordings: `.wiq` files

`walksnail_view record` writes them, `walksnail_view decode` and `tools/walkiq.py` read them. A file is what came over USB
(`include/walk_stream.h`) behind a header. All numbers are little-endian, 32 bits, unsigned unless said.

```text
file    header (64 bytes), then windows
window  head (64 bytes), tail (64 bytes), samples (tail word 2 x 4096 samples), blocks (tail word 14: so many bytes)
```

The last word of each 64-byte record is a check: begin with 0x5a5a5a5a; for each of the 15 words before, turn left by 5 bits and XOR the word.

## Header

| Word | Content |
|---|---|
| 0 | `WIQF` |
| 1 | version, 1 |
| 2 | samples a second, 22,400,000 |
| 3 | kHz at 0 Hz |
| 4 | format, antenna or pair << 8 |
| 5 | gain asked for, dB (signed); 1000: gain control |
| 6 | 1: windows follow bursts, 0: continuous |
| 7 | samples in a chunk, 4096 |
| 8 to 14 | 0 |

## Formats

| Number | Name | Bytes a sample | Content |
|---|---|---|---|
| 0 | `quad8` | 8 | I, Q of antennas 0, 1, 2, 3; signed 8 bits |
| 1 | `one16` | 4 | I, Q of antenna 0 or 1; signed 16 bits, 12 in use |
| 2 | `pair8` | 4 | I, Q of antennas 0 and 1 (pair 0) or 2 and 3 (pair 1); signed 8 bits |
| 3 | `one8` | 2 | I, Q of one antenna; signed 8 bits |

An 8-bit value is a 12-bit one without its low four bits. Readers here multiply it by 16.

## Head of a window

| Word | Content |
|---|---|
| 0 | `WIQH` |
| 1 | number of the window since the start. One that is missing was lost on USB, or dropped because the disk was too slow |
| 2 | number of its first sample, 0 to 22,937,599: the radio's timer, which starts again every 1024 ms |
| 3 | chunks it should have |
| 4 | format, as above, and what the DSP was to do << 16 (`WALK_DSP_*` in `include/walk_stream.h`) |
| 5 | id of the plan it belongs to |
| 6 | kHz at 0 Hz |
| 7 | gain steps of antennas 0 to 3, a byte each: 45 dB less 2 dB a step |
| 8 to 11 | mean power of antennas 0 to 3 in an earlier window, I^2 + Q^2 on the 12-bit scale |
| 12 | windows left out so far because the radio was late |
| 13 | outer amplifiers that are on, a bit an antenna |
| 14 | how often the number in word 2 has started again. `word 14 x 22,937,600 + word 2` never goes back |

## Tail of a window

| Word | Content |
|---|---|
| 0 | `WIQT` |
| 1 | the same number as in the head |
| 2 | chunks that follow |
| 3 | how many of them, from the first on, are surely right. The ring had come round to the others while they were read: do not use them |
| 4 | samples the ring was ahead at most when a chunk's turn came |
| 5, 6, 7 | the radio CPU's cycles spent copying, waiting for USB, waiting for samples |
| 8 | samples by which looks at timer and ring disagreed at the start |
| 9 to 12 | the radio's clip counters of antennas 0 to 3 |
| 13 | heartbeat of the radio program |
| 14 | bytes of blocks behind the samples; the DSP << 16: 0 not used, 1 runs, 2 no program, 3 does not answer |

All sample numbers of one recording may be off by the same few samples.

## Blocks

With `--dsp` the radio's DSP decodes the burst in each window besides, one antenna of it (`docs/avatar/DSP.md`). Behind the samples lie up to four blocks: the words, 384 bytes for each of 8, 16 or 24
pairs, then a record "WIQB" (`WALK_B_*` in `include/walk_stream.h`). `tools/walkiq.py` passes over them.

```sh
walksnail_view record --channel=N --out=vtx.wiq --format=one8 --antenna=0 --bursts --dsp=qpsk --ports=2 --seconds=10
walksnail_view compare vtx.wiq -v
```

`compare` runs the C receiver over the samples of each burst, told the same as the DSP, and counts words: right in both, only in one, right in both but not the same. The last must be 0,
and so must the bursts whose start, carrier and scale are not the same numbers. Words only in C are ones that the DSP had no time for. Modulation and ports have to be right: `walksnail_view decode` of an
earlier recording says them in its last line, as the options for `record`.

## On a PC

```sh
python3 tools/walkiq.py info   vtx.wiq                    # gaps, levels, clipping, bursts and their distance
python3 tools/walkiq.py bursts vtx.wiq out --antenna 0    # whole bursts for the decoder's checker
python3 docs/avatar/check_decoder.py --vectors out --candidate '/tmp/avatar_iq_file {iq}' --reference decode_file tables.bin
python3 tools/walkiq.py raw    vtx.wiq vtx.cs8            # one antenna without a break, gaps are zeros
```

`bursts` finds start signals by themselves: four times the same 1024 samples. The checker has nothing to compare a recording with unless it
gets the reference decoder, or `--expected` was given to `bursts`; it then fails. That is on purpose. `avatar_iq_file` alone prints what it can read.
