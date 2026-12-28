# The Avatar reference receiver

The Walksnail Avatar's 20 MHz video burst in integer C: samples in, HEVC access units and OSD screens out. It is the reference
for DSP kernels, so every stage is a function with its own result in `avatar_burst` (`include/avatar_rx.h`), and uses only
operations the CEVA-XC has (`include/avatar_fx.h`). It was written from `docs/avatar/PROTOCOL.md`.

```text
include/avatar_phy.h      service/avatar_phy.c       numbers, sequences, orders of the burst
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
| 1. Find | `avatar_find` | place, metric, turn between repeats | Input shifted down to 11 bits and a sign. Sums over 64 samples, times 1/64, then over 3072. Metric Q15, squared correlation; threshold 2048 (1/16) |
| 2. Lock | `avatar_lock_on` | scale, DC, first path, carrier | Samples times 2^up: RMS of I and of Q is 2048 to 4095, clipped at 16383. DC on that scale, from 2048 samples before the burst. Carrier step 2^-32 circles a sample. Impulse response in 32-bit power |
| 3. Tones | `avatar_row` | `row` | 1/256 transform; unit about 560 to 1100. Carrier turned out before it, delay after it. The window begins 48 samples before the first path, and a delay of 80 samples in it becomes 0 |
| 4. Pilots | `avatar_pilots` | `pilot` | as `row`, signs taken off |
| Follow | `avatar_follow` | `step`, `rate`, `late` | Pilots times 8, clipped at 32760, against those 3 (two ports: 6) symbols before. `late` 2^-16 samples, `rate` 2^-24 samples a symbol. 1/8 (1/16) of what is seen is taken |
| 5. Channel | `avatar_channel` | `h` | Sum of the 3 sights of each pilot place in 9 symbols or 9 pairs: 3 units. 13 taps, Q15. Plus 6 for the rounding, clipped at 8191, times 4: 12 units |
| Weights | `avatar_weigh` | `weight` | Q15, 32768 is 1: least pilot error of all antennas by this one's |
| 6. Equalise | `avatar_equalise` | `soft`, `gain` | `y conj(h) >> 15`, clipped sum over antennas. `gain` is 3 times what a point of size 1 has in `soft`; it is not divided out |
| 7. Soft bits | `avatar_word_soft` | 2304 values of 16 bits | On the scale of `soft`. Above 0 means bit 0. Borders between points are `gain` times Q15/3 constants: 6908 at 16QAM, 6742 and 3371 at 64QAM. As sent: the parity half is not turned over |
| 8. Code words | `avatar_decode` | 144 bytes a word, a bit each: all checks hold | Layered min-sum times 7/8, at most 12 passes (`ar8030_ldpc.c` through `avatar_ldpc.h`), then the scrambler |
| 9. Stream | `avatar_stream_block` | access units, OSD screens, status | bytes |

The modulation is not read from the header, whose code is not known. The receiver tries all five on the first block's soft values
and takes the one with the fewest failing checks (`avatar_find_mod`). 64QAM at rate 2/3 is not there: its code is not in the protocol document.

## Stage 9

* A block's 288-byte parts repeat its header. Parts with two right code words are used even if others of the block are wrong; the header must be the same in all of them.
* Blocks go out in the order of their sequence numbers. Repeats are dropped, or fill in what was wrong the first time. A missing one is
  given up when 12 later ones are there, or after 12 blocks that could not be read. Three numbers in a row far from the expected one start the count anew.
* After a loss nothing is passed on until the next start code, and the cut NAL unit is dropped. The picture goes on without it.
* Pictures start with a key picture that has its parameter sets.
* A picture ends with its suffix SEI message, whose length is in the message. It is given on with that byte, so the first slice of the next picture is not waited for.
* OSD: MSP version 2 whole-screen frames, and version 1 DisplayPort commands.

## How it was checked

`test/host-tests.sh` runs all of it.

* `docs/avatar/check_decoder.py` with `test/avatar_iq_file.c`: all 14 vectors, 60 blocks, are read with the stored content; also at 17 dB with 7 kHz carrier offset.
  These are calculated signals, some of them made by the reference project's own tool. None was received on air.
* `test/avatar_rx_test.c`: bursts of an independent sender (`test/avatar_sim.c`) in all modulations, one and two ports, one to four antennas, with
  offsets, echo, DC, phase noise, weak and loud input. ASan and UBSan find nothing.
* `test/avatar_stream_test.c`: order, repeats, losses, damage, garbage. `test/avatar_receiver_test.c`: an H.265 file through radio path and receiver comes out with the same bytes.

What no test here can show: that a real VTX sends what the protocol document says, and how the goggles' front end behaves.

## Sensitivity

SNR of a carrier at one antenna at which 1 code word in 100 is lost, by `test/avatar_sens.c` with 24 bursts a point. Points are 0.25 dB
apart, with a straight line between them. All receivers of a table get the same samples. Differences below 0.05 dB mean nothing.

@@TABLES@@
