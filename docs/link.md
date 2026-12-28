# From the radio to Linux

```text
L1C   RXDFE at 22.4 MS/s -> IQ ring, 4 ms in shared memory (upstream's)
AP    cuts windows out of the ring by the timer, sends them over USB     dsp/m7/ap_stream.h, ap_copy.h, include/walk_stream.h
Linux one thread reads USB and puts windows together                     service/walk_feed.c, s2_bridge_port()
      finds the start signal, plans the next windows, unpacks            service/walk_link.c, walk_track.c
      receiver (docs/avatar-rx.md) or file (docs/walkiq.md)
DSP   once the signal is known: decodes each burst out of the ring       docs/avatar/DSP.md; the AP sends words in place of samples
L1C   gain: by the power within windows, changed behind a window         include/walk_gain.h
```

It receives only. The new bridge command, 23, starts, changes and stops the stream. It carries no address and no register.

## Words in place of samples

The DSP was given no command of its own. Bits 8 to 15 of a plan's `pick` say what it is to do with the burst of each window: modulation, one or two ports, a port that is silent, the antenna,
and whether samples are wanted besides. The AP refuses other values. All addresses are fixed in the firmware.

After the samples, or without them, the AP sends each of the four blocks as soon as it is decoded: 384 bytes for a pair of code words, and a record ("WIQB") with the words that are right,
the passes, how late it was, and what the start signal gave. The trailer's word 14 has the bytes of blocks and the DSP's state. A window with samples and words is 1.7 MB/s more than
one with samples only at QPSK, 5.2 MB/s at 64QAM. Without samples that is all there is.

`join` begins with samples. The receiver on Linux decodes a burst now and then, and with that knows modulation and ports. Then the host picks the antenna whose start signal is most
like itself, and asks for words only. After 8 windows in a row without a right word it takes samples again, because the transmitter may have changed its modulation. If the
DSP has no program or does not answer, it stays with samples. `join --dsp=off` never uses it.

## Windows

A burst with its start signal lasts 119,296 samples (5.326 ms) of each 7163.055 us. The ring holds 89,600 samples (4 ms), so a burst never lies in it as a whole:
the AP sends each chunk of 4096 samples once it is complete, and then checks by the ring's write address that it was not written over meanwhile.
A window is 31 chunks: 5120 samples before the start signal, the burst, 2560 behind it.

The host sends a plan: first sample, period, length. The AP keeps to it without further orders, so a late host costs nothing but windows.
While no burst is known, the period is 5/4 of a frame's, and a start signal turns up within some windows. After three in their place the
receiver counts as locked. 42 windows without one (0.3 s) begin the search anew.

The goggles' beacon looks a little like a start signal. Until lock, the best match in a window counts, and a better one elsewhere replaces an earlier choice.

## Bandwidth

Calculated: bytes in windows over time.

| Format | Windows on bursts | Continuous |
|---|---|---|
| four antennas, 8 bits | 141.8 MB/s | 179.2 |
| two antennas, 8 bits; or one at 16 | 70.9 | 89.6 |
| one antenna, 8 bits | 35.5 | 44.8 |

What is known of this USB link, all measured by others with other programs:

* 94 MB/s in upstream's stream of 8 KiB frames; OpenOFDM recorded 61.4 MB/s to the SD card for 28 s.
* 64 KiB straight out of the ring took less than 170 us by a comment in upstream's source, which would be 385 MB/s. Upstream's status page says that
  179 MB/s is more than USB takes. Both cannot be the whole story.

So one antenna, and probably two, are within what was seen. Four antennas on bursts are not proven. In the model of the radio, four antennas
at 160 MB/s lose nothing, and at 120 MB/s windows are cut or left out.

## Can the A55 decode in time? No, not with this receiver

The reference receiver and `walk_link.c`, compiled as `mod.json` has them (NDK r27c, `-O3 -mcpu=cortex-a55`), were run in qemu-aarch64 with a plugin that counts
instructions, over the recordings that `test/walk_link_test.c` writes. This counts instructions. It does not measure time.

| Signal | Million instructions a window |
|---|---|
| QPSK, 1 antenna | 115 |
| 16QAM, 1 antenna | 146 |
| QPSK, 2 antennas | 191 |
| 16QAM, 2 ports, 2 antennas | 227 |
| 64QAM, 4 antennas | 403 |

A core of 1.2 GHz has 8.6 million cycles in 7163 us, and an A55 starts at most two instructions a cycle. So 17.2 million is the most one core could do,
and 68.8 million all four. **Even the smallest case is 6.7 times too much for one core and 1.7 times too much for all four at that limit.** With one instruction a
cycle, which is an assumption, it is 13 times too much for one core at QPSK with one antenna and 47 times at 64QAM with four.

92 to 94% of the instructions are not vector instructions. The transform, the channel filter and the products are written value by value, and the compiler does not turn them into vector code.
A version with vector instructions, or on the DSP, would need far less. How much less was not measured.

What follows:

* `join` without the DSP works as a chain, but drops most windows. It will not show steady video. It says so with "dropped" in its line a second.
* `record` does not decode and does not depend on this.
* `walksnail_view decode FILE.wiq` measures the real time on the goggles, without the radio.

## Gain

Upstream's control measures all the time, every 8 ms. Here another pair of goggles calls the transmitter 350 us before each burst and may be near and loud. So the
L1C takes the power each ms within the window, uses the middle value, and changes the gain only behind the window. Levels are upstream's.
Without windows for 128 ms the old control takes over. In a continuous recording windows do not lie on bursts, so the gain can change within one:
use `--gain` there once the level is known.

## What was tested

`test/host-tests.sh`, on a PC:

* `walk_stream_test`: the AP firmware itself on a model of timer, ring and USB. Each sample is the one its number says, in all formats, over the timer's
  wrap. With slow USB and slow copying, what is called good is good. A host that dies does not hang the radio.
* `walk_link_test`: an H.265 file as Avatar bursts through noise, AP firmware, link and receiver: the same bytes come out, in five cases with
  samples and three with the DSP's model; two more record both and compare them.
* `walk_dsp_test`: the AP firmware with a model of the DSP: not loaded, damaged, dead, dying within a burst, up to 6 times too slow, stopped and started again. The samples and windows do not
  suffer, and no word is called right that is not. Then the change from samples to the DSP, over a change of modulation, and back.
* `walk_track_test`: clocks up to 100 ppm off, a third of the bursts missing, a beacon, silence, a jump.
* `walk_gate_test`: the L1C program with a front end whose level follows its gain; something 30 dB louder between bursts changes nothing.
* `walkiq_test.py`: vectors through AP firmware, recorder, `walkiq.py` and `check_decoder.py`; a lost transfer, a full disk, a cut file.

The model is ours. It shows that the parts fit each other. It says nothing about the chip.

## Questions for the hardware

| # | Question | How to see it | If not |
|---|---|---|---|
| 1 | Does the radio start and stream at all? | `record` writes windows, `info` shows no gaps | status in the last line: 0xe0000007 the ring is not as expected, 0xe0000008 see 2 |
| 2 | Does the ring keep its place against the timer, over minutes and after tuning? | distance of bursts in `info` near 160,452 samples; tail word 8 small | numbers of samples drift; the stream must look again now and then |
| 3 | How far is the write address ahead of what is in memory? 128 samples are allowed | noise or old samples at the end of chunks; bursts that do not decode at strong signal | raise `STREAM_READY` |
| 4 | Does copying out of uncached memory keep up? One chunk has 183 us | tail word 5 over the number of chunks: below 76,000 cycles | copy with DMA, or `quad8` |
| 5 | What does USB carry in each format? | `cut`, `skipped`, `lost` in `info`; tail words 4 and 6 | fewer antennas |
| 6 | Does the radio reset under load, as in one of upstream's trials? | a recording of some minutes | shorter windows, less copying |
| 7 | Is 0x732c0000 to 0x732dffff free while our firmware runs? | `one8` and `quad8` show the same signal; no odd chunks in `one8` | another buffer |
| 8 | Does tuning to an exact kHz work, and is 0 Hz there? | carrier offset of the bursts within some kHz | `s2_bridge_tune_5g()`, 500 kHz off |
| 9 | Is the front end flat over 20 MHz at 22.4 MS/s? | spectrum of a `raw` file | other filter setting |
| 10 | Do upstream's gain levels suit this signal at 8 bits? | power in `info` 40 to 59 dB, no clipping; decoding at several fixed gains | other levels in `walk_gain.h` |
| 11 | How long is the signal disturbed after a gain step? | bursts right behind a step in word 7 | change it earlier in the gap |
| 12 | Do the L1C's looks at the ring (128 reads each ms) disturb the DMA? | gaps with gain control that are not there with `--gain` | look less often |
| 13 | Is the SD card fast enough for 45 MB/s, and does 128 MB of RAM fit? | `dropped` in `record`'s lines | `--bursts`, 36 MB/s |
| 14 | How long does a window take to decode? | `walksnail_view decode` | see above |
| 15 | Does the beacon of the other device disturb finding or gain? | `record` with `--bursts` beside it | larger distance, `--gain` |
| 16 | Does the transmitter keep to 7163.055 us? | distance in `info` | `WALK_PERIOD_256` |
| 17 | Is nothing transmitted? | a spectrum analyser or a second receiver at the goggles | stop |
