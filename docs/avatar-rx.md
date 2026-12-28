# The Avatar reference receiver

The Walksnail Avatar's 20 MHz video burst in integer C: samples in, HEVC access units and OSD screens out. It is the reference
for DSP kernels, so every stage is a function with its own result in `avatar_burst` (`include/avatar_rx.h`), and uses only
operations the CEVA-XC has (`include/avatar_fx.h`). It was written from `docs/avatar/PROTOCOL.md`.

```text
include/avatar_phy.h      service/avatar_phy.c       numbers, sequences, orders of the burst
include/avatar_code.h     service/avatar_code.c      the code's decoder and bit order
include/avatar_fx.h       service/avatar_fft.c       products, angles, the transform
include/avatar_tables.h   dsp/ceva/avatar_tables.py  circle and channel filter (generated, committed)
include/avatar_rx.h       service/avatar_rx.c        stages 1 to 8
include/avatar_stream.h   service/avatar_stream.c    stage 9: blocks to access units, OSD, status
include/walk_receiver.h   service/avatar_receiver.c  the shell's interface: walk_receiver_radio()
```

## Arithmetic

| Operation | Rule |
|---|---|
| Product of complex 16-bit values, one conjugated or not | 32-bit sum, shifted right by 15, rounded down, low 16 bits kept (`avatar_mulc`, `avatar_mul`) |
| Sum of 16 bits | wraps, except where the table below says "clipped" |
| Clip | to plus and minus the same number (`vmin16` and `vmax16`) |
| Angle | 32 bits, 2^32 is a full circle, so sums wrap as they should |
| Turning a row | entry n is `fine[n % 64] * coarse[n / 64]`: two tables of 64 and 32 values a row |
| Transform | the four-step kernel of `dsp/ceva/sdk/dsp_kernels.py` with one more halving in its first stage: 1/128 of the sum at 1024 points, 1/256 at 2048 |

`test/avatar_fft_dsp.py` runs the DSP kernels in the simulator and compares them with `avatar_fft()`: the same to the bit.

## Stages and their formats

All values are signed 16-bit I and Q unless said. "Unit" is what a data tone of mean power has at that place, typical for one antenna
and a flat channel.

| Stage | Function | Result | Format |
|---|---|---|---|
| 1. Find | `avatar_find` | place, metric, turn between repeats | Input shifted down to 11 bits and a sign. Sums over 64 samples, times 1/64, then over 3072. Each antenna by its own power, all together or the best alone. Metric Q15, squared correlation; threshold 1024 (1/32) |
| 2. Lock | `avatar_lock_on` | scale, DC, first path, carrier | Samples times 2^up: RMS of I and of Q is 2048 to 4095, clipped at 16383. DC on that scale, from 2048 samples before the burst. Carrier step 2^-32 circles a sample. Impulse response in 32-bit power |
| 3. Tones | `avatar_row` | `row` | 1/256 transform; unit about 560 to 1100. Carrier turned out before it, delay after it. The window begins 48 samples before the first path, and a delay of 80 samples in it becomes 0 |
| 4. Pilots | `avatar_pilots` | `pilot` | as `row`, signs taken off |
| Follow | `avatar_follow` | `step`, `rate`, `late` | Pilots times 8, clipped at 32760, against those 3 (two ports: 6) symbols before. `late` 2^-16 samples, `rate` 2^-24 samples a symbol. 1/8 (1/16) of what is seen is taken |
| 5. Channel | `avatar_channel` | `h` | Sum of the 3 sights of each pilot place in 9 symbols or 9 pairs: 3 units. 13 taps, Q15. Plus 6 for the rounding, clipped at 8191, times 4: 12 units |
| Weights | `avatar_weigh` | `weight` | Q15, 32768 is 1: least pilot error of all antennas by this one's |
| 6. Equalise | `avatar_equalise` | `soft`, `gain` | `y conj(h) >> 15`, clipped sum over antennas. `gain` is 3 times what a point of size 1 has in `soft`; it is not divided out |
| 7. Soft bits | `avatar_word_soft` | 2304 values of 16 bits | On the scale of `soft`. Above 0 means bit 0. Borders between points are `gain` times Q15/3 constants: 6908 at 16QAM, 6742 and 3371 at 64QAM. As sent: the parity half is not turned over |
| 8. Code words | `avatar_decode` | 144 bytes a word, a bit each: all checks hold | Layered min-sum times 7/8, at most 12 passes (`avatar_code.c`), then the scrambler |
| 9. Stream | `avatar_stream_block` | access units, OSD screens, status | bytes |

The modulation is not read from the header, whose code is not known. The receiver tries all five on the first block's soft values
and takes the one with the fewest failing checks (`avatar_find_mod`), and again on the next block if nothing was right. A silent block is never taken for data. 64QAM at rate 2/3 is not there: its code is not in the protocol document.

## Stage 9

* A block's 288-byte parts repeat its header. A block with wrong words is equalised again with the channel over 3 symbols; words right in either try are used. Parts with two right code words are used even if others of the block are wrong; the header must be the same in all of them.
* Blocks go out in the order of their sequence numbers. Repeats are dropped, or fill in what was wrong the first time. A missing one is
  given up when 12 later ones are there, or after 12 blocks that could not be read. Three numbers in a row far from the expected one start the count anew.
* After a loss nothing is passed on until the next start code, and the cut NAL unit is dropped. The picture goes on without it.
* Pictures start with a key picture that has its parameter sets.
* A picture ends with its suffix SEI message, whose length is in the message. It is given on with that byte, so the first slice of the next picture is not waited for.
* OSD: MSP version 2 whole-screen frames, and version 1 DisplayPort commands.

## How it was checked

`test/host-tests.sh` runs all of it.

* `docs/avatar/check_decoder.py` with `test/avatar_iq_file.c`: all 17 vectors, 63 blocks, are read with the stored content, also at 17 dB. 8 vectors were made by the
  reference project's own generators, the others by the model that belongs to the protocol document. All are calculated; none was received on air.
  `ref_qpsk`, `ref_16qam` and `ref_64qam` hold one block without a start signal, so stages 1 and 2 are left out for them.
* `test/avatar_clean_test.py`: on all 17 vectors, at every modulation, no check of any code word fails before correction, and no bit is corrected. The samples go in at
  16 bits there. Rounded to 12 bits as a converter would, one bit of the 442,368 in `64qam_1port` falls over its border.
  `test/avatar_rx_test.c` asks the same of bursts of its own at every modulation, and shows the opposite at BPSK and QPSK: with the odd block row one place off, the
  data comes out right, but 96 right bits a word get changed.
* `test/avatar_code_test.c`: the decoder in `service/avatar_code.c` gives the same bits, checks and changes as `service/ar8030_ldpc.c` behind `include/avatar_ldpc.h`, over 3000 words.
* `test/avatar_rx_test.c`: bursts of an independent sender (`test/avatar_sim.c`) in all modulations, one and two ports, one to four antennas, with
  offsets, echo, DC, phase noise, weak and loud input.
* `test/avatar_stream_test.c`: order, repeats, losses, damage, garbage. `test/avatar_stream_fuzz.c`: right and wrong MSP frames, messages, NAL units and
  headers in random mixtures. Both run under ASan and UBSan. `test/avatar_receiver_test.c`: an H.265 file through radio path and receiver comes out with the same bytes.

What no test here can show: that a real VTX sends what the protocol document says, and how the goggles' front end behaves.

## Sensitivity

**These tables are not checked by any test.** They were made by hand with `test/avatar_sens.c`, which `test/host-tests.sh` does not run because it takes some half an hour on four cores. To make
them again: `avatar_sens 24`.

They show the SNR of a carrier at one antenna at which 1 code word in 100 is lost. Each point has 24 bursts, which are 1536 code words at QPSK, 3072 at 16QAM and 4608 at 64QAM,
so at QPSK the 1% are some 15 words. Points are 0.25 dB apart, with a straight line between them. All receivers of a table get the same samples, so their differences are
better known than the values themselves. Differences below 0.05 dB mean nothing. With echoes the 24 random phases are few, and the values are rougher.

The floating-point receiver they are compared with is our own (`test/avatar_sim.c`), as are sender and radio path. There is no outside figure to compare with.

### What each simplification costs

One path, one antenna, noise only. Each line adds one simplification to those above it.

| Receiver | QPSK | 16QAM | 64QAM | QPSK, 2 ports | 64QAM, 2 ports |
|---|---|---|---|---|---|
| Floating point; time, carrier and channel known; exact soft bits; sum-product, 50 passes | 1.50 | 6.78 | 11.29 | 1.50 | 11.28 |
| Soft bits by the nearest points | 1.50 | 6.78 | 11.28 | 1.50 | 11.28 |
| Min-sum times 7/8, 50 passes | 1.58 | 6.87 | 11.44 | 1.57 | 11.42 |
| 12 passes | 1.83 | 7.25 | 11.80 | 1.83 | 11.79 |
| Channel measured from pilots | 2.13 | 7.51 | 12.05 | 2.53 | 12.30 |
| Time, carrier and clock measured | 2.14 | 7.52 | 12.07 | 2.54 | 12.32 |
| **Fixed point: this receiver** | **2.15** | **7.53** | **12.11** | **2.55** | **12.36** |

Fixed point costs 0.01 to 0.04 dB. The number of passes and the channel measurement cost most.

### Leaving something out, or in

Against the fixed-point receiver, in dB.

| Change | QPSK | 64QAM | 16QAM, 2 ports |
|---|---|---|---|
| 6 passes | +0.65 | +0.99 | +0.86 |
| 8 passes | +0.29 | +0.44 | +0.43 |
| 25 passes | -0.14 | -0.27 | -0.26 |
| Channel over 3 symbols or pairs only | +0.50 | +0.47 | +0.94 |
| Soft bits clipped at 127, not scaled | +0.03 | +0.02 | +0.03 |
| at 63 | +0.41 | +0.34 | +0.45 |
| at 31 | +0.92 | +1.11 | +1.13 |
| Nearest pilot place in place of the filter (floating point) | +1.07 | +1.37 | +1.89 |

Clipping at 127 fits an 8-bit LDPC kernel for one antenna. With more antennas the soft values grow, so such a kernel needs a shift first; that was not measured.

### Antennas

| Case | Floating point | Fixed point | Not weighed |
|---|---|---|---|
| QPSK, 2 antennas | -0.75 | -0.72 | -0.73 |
| QPSK, 4 antennas | -3.51 | -3.49 | -3.50 |
| 64QAM, 2 ports, 4 antennas | 6.47 | 6.51 | 6.50 |
| QPSK, 2 antennas, one with 10 dB more noise | 1.89 | 1.97 | 6.81 |

### Troubles

"Known" is floating point that is told time, carrier and channel, with 12 passes of min-sum. "Echo" is a second path, its amplitude and its delay.
"Moving": the paths' carriers are shifted by plus and minus half of the number; 1000 Hz is about 26 m/s towards one path and away from the other at 5.8 GHz.

| Case | Known | Floating point | Fixed, 9 symbols | Fixed, 3 symbols | One channel a block |
|---|---|---|---|---|---|
| Carrier 20 kHz off, QPSK | 1.85 | 2.07 | 2.08 | 2.66 | 2.10 |
| Carrier 20 kHz off, 64QAM | 11.78 | 12.07 | 12.12 | 12.58 | 12.07 |
| Clock 20 ppm off, QPSK | 1.90 | 2.10 | 2.12 | 2.60 | 2.23 |
| Clock 20 ppm off, 64QAM | 11.86 | 12.11 | 12.18 | 12.60 | 13.58 |
| Echo 0.7, 40 samples, QPSK | 3.09 | 3.48 | 3.49 | 4.04 | 3.47 |
| Echo 0.7, 90 samples, QPSK | 3.11 | 3.62 | 3.64 | 4.26 | 3.57 |
| Echo 0.5, 130 samples, QPSK | 2.64 | 4.86 | 4.87 | 5.34 | 4.88 |
| Echo 0.5, 40 samples, 64QAM | 12.75 | 12.98 | 13.15 | 13.66 | 12.96 |
| Moving 200 Hz, QPSK | 2.61 | 2.94 | 2.96 | 3.54 | 3.20 |
| Moving 200 Hz, 64QAM | 12.72 | 13.25 | 13.40 | 13.64 | 15.84 |
| Moving 1000 Hz, QPSK | 2.67 | 4.41 | 4.38 | 3.60 | 5.51 |
| Moving 1000 Hz, 64QAM | 13.19 | not at 30 | not at 30 | 14.39 | not at 30 |
| Phase noise 0.03 rad a symbol, 64QAM | 11.80 | 12.07 | 12.12 | 12.61 | 12.08 |
| Input of 12 converter steps RMS, 64QAM | 11.82 | 12.09 | 12.13 | 12.60 | 12.08 |

The columns "9 symbols" and "3 symbols" each use one window only. The receiver as it is set (`again`) takes 9, and 3 for blocks that had wrong words. That costs nothing on a still
channel, and needs 3.60 dB in place of 4.39 (moving 1000 Hz, QPSK), 14.37 dB in place of no reception (64QAM), and 13.32 dB in place of 13.40 (moving 200 Hz, 64QAM).


* The carrier's place among steps of 21.875 kHz is told to the floating-point receiver; the fixed-point one finds it.
* Without following the clock, 20 ppm cost 0.7 dB at 64QAM. In the other cases it makes no difference above 0.1 dB.
* Taking out the common phase of each symbol gains 0.07 dB with that phase noise and up to 0.2 dB when moving; else nothing.
* An echo later than about 96 samples falls outside the channel filter: 2.2 dB lost at 130 samples.

## Known limits

* If a VTX sends the same start signal from both ports, the two can cancel at one antenna, and the burst is not found though its data would be readable. The
  goggles know when a burst is due, so a place could be predicted. That is not written. With several antennas it is unlikely.
* The follower and the layout test take all antennas alike. With one antenna much noisier than the other the clock estimate gets rough (tens of ppm).
* The receiver works on whole bursts in memory. Stages 3 to 8 could run symbol by symbol, 4 symbols behind (two ports: 9).
* `walk_receiver_radio()` is in the build (`mod.json`), and `join` and `decode` give it samples (`docs/link.md`). Its speed on the goggles was not measured; counted
  instructions say that it is far too slow there for live video.
