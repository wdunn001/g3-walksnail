# Avatar receiver on the DSP: programs, image, schedule, times

`dsp/ceva/avatar_front.py` makes CEVA-XC4500 programs for stages 3 to 7 of the reference receiver, `service/avatar_rx.c` (`docs/avatar-rx.md`), bit for bit.
The input is a symbol's samples, the output a pair of code words' soft values as `dsp/ceva/avatar_ldpc.py` takes them. There is no second C receiver:
`service/avatar_front.c` only makes the DSP's tables. Numbers in brackets are sections of `PROTOCOL.md`.

It covers QPSK, 16QAM and 64QAM at rate 1/2, one and two ports, one antenna, and soft values of at most 127 (`limit` in `avatar_config`). BPSK, more antennas,
and finding the modulation are not in it.

`dsp/ceva/build_avatar_dsp.py` makes the image from these programs and the decoder. "The image" and what follows it, below, describe mailbox, schedule and budget; the parts
before that describe the programs.

Nothing here has run on the goggles. Every packet count is the simulator's.

## Programs

The host (the AP's M7; `include/avatar_lead.h`) does the angles, and writes where things are into the job words (`JOB` in `avatar_front.py`).

| Program | In C | What it does |
|---|---|---|
| `row` | `avatar_row()` | The window brought to size, the offset taken off, turned by the carrier; the transform; 1728 carriers in ascending order, turned by the delay, signs taken off |
| `follow` | `avatar_follow_sums()` | The pilots against those 3 symbols (two ports: 6) before. The host puts the sums into `avatar_follow_by()` |
| `channel` | `avatar_channel()`, `avatar_phase_sum()` | The pilots of 9 symbols or 9 pairs, or of 3, on one grid; the filter of 13 taps; the pilots along the result. The host makes the angle |
| `soft` | `avatar_equalise()` | One symbol or a pair of them: equalised, soft bits, into the block's planes |
| `pair` | `avatar_word_soft()`, `avatar_decode()` | Two code words' soft values in the decoder's order, and the decoder |

`avatar_row_next()`, `avatar_follow_sums()`, `avatar_follow_by()` and `avatar_phase_sum()` were cut out of the reference's functions for this. What it calculates did not change.

**The window.** There is one, `avatar_row_next()`'s: 2048 samples, 48 before the end of the prefix, moved with the sender's clock. The C receiver, the C test, the vectors
and the simulator all take it from there. No sample is copied or rotated: the delay is turned out of the tones.

**Order.** Symbol r's channel needs 4 symbols after it, with two ports up to 9. `row` and `follow` run ahead by that. All 12 symbols of a block are done before its first
pair. If a word is wrong, `channel` and `soft` can run again over 3 symbols, for a channel that changes fast (`again`); the rows are still there.

**The transform** is the SDK's with the first stage halving, as in `test/avatar_fft_dsp.py`: 1/256 of the plain sum.

**Signs.** One row of signs does pilots and data: the pilot at K is always -1 times the carrier sign at K, because P at every ninth place is A backwards. The C test
compares all 50 symbols of both layouts with 4.2 and 5.

**The filter.** Pilots lie on every third carrier. Each value is also put on its two neighbours, so tap k is the same shift for all carriers, and its weights repeat
after 3 carriers, which is 3 vectors. The first 2 vectors and the last 3 have weights of their own.

**Soft values that are all 0 look right to the decoder:** that is the inverted code's word for data 0. `avatar_decode()` asks `silent()` first. For the DSP the AP does
that: a block with fewer than 6 symbols whose phase sum is not 0 is not decoded. The A55 also refuses a word whose 1152 raw bits are all 0.

**Where it is not equal to C:** with two ports the C code limits the sums of two products to 16 bits, the DSP lets them wrap. For that a tone has to be at least 11,585
on the row's scale, with the channel at its limit. It did not happen in any check, with noise up to full scale among them.

## Formats

| What | Format |
|---|---|
| Row | 1760 words, I in the low half: K = -864 to 895 in ascending order with K = 0 in it. K = 0 and those above 864 are 0. Pilots are -1 times what C has in `pilot`, data is as if the sign were off |
| Channel | A row for each port, C's `h`. Two buffers: one is made while the other is in use |
| Plane | One kind of bit: the first, second or third of I and of Q. Six rows of 1760 words. Row s has symbols s and s + 6 of the block. A word's bytes from the lowest: I of s, I of s + 6, Q of s, Q of s + 6 |
| Pair p | Code words p and p + half a block: the same bit six symbols on, so both come with one word |
| Pair's table | 1152 words, 4608 bytes, `cells`. 32 bits of the word take 16 words, the first 16 bits in the low halves. A cell: bits 0..13 the word in a plane, bit 14: Q, bit 15: the pair's words change places |
| Which plane | `kind`, the same for all pairs of a modulation |
| Order of a word | the decoder's: place 96 c + i has code bit 96 c + (i + turn[c]) mod 96 |

There are 8, 16 and 24 pair tables for QPSK, 16QAM and 64QAM: 48, or 221,184 bytes, for each layout. The pilots lie elsewhere with two ports, so
the tables of one layout do not serve the other. They lie in shared memory and come by DMA one at a time.

## Packets

A burst lasts 7163.055 us, which is 5,959,662 packets at 832 a microsecond. `avatar_front.py cost` makes these numbers. "Before" is this program's first version, with a
channel tracker of its own (commit 9f1d865).

| | QPSK | 16QAM | 64QAM |
|---|---|---|---|
| **50 symbols, one port** | **908,280** | **958,176** | **1,023,768** |
| of a burst | 15.2 % | 16.1 % | 17.2 % |
| before | 894,984 | 983,238 | 1,042,072 |
| **50 symbols, two ports** | **992,334** | **1,042,230** | **1,107,822** |
| of a burst | 16.7 % | 17.5 % | 18.6 % |
| before | 931,327 | 1,019,351 | 1,078,195 |
| Pairs a burst | 32 | 64 | 96 |
| **Soft values of all pairs, 6,159 each** | **197,088** | **394,176** | **591,264** |
| before, 4,345 each | 139,040 | 278,080 | 417,120 |
| Left for decoding a pair, one port | 151,697 | 71,989 | 45,257 |
| before | 153,926 | 73,412 | 46,880 |
| Left for decoding a pair, two ports | 149,070 | 70,676 | 44,381 |
| A block's 12 symbols again over 3 symbols, one port | 113,808 | 126,282 | 142,680 |
| the same, two ports | 136,272 | 148,746 | 165,144 |

| Step, 50 symbols | One port | Two ports |
|---|---|---|
| Size, offset, carrier | 111,050 | 111,050 |
| Transform | 193,300 | 193,300 |
| Delay, signs | 57,800 | 57,800 |
| Follower's sums | 90,898 | 85,096 |
| Channel | 308,544 | 373,920 |
| Phase sums | 72,144 | 83,856 |
| Equaliser | 31,776 | 44,544 |
| Soft bits and planes, QPSK / 16QAM / 64QAM | 42,768 / 92,664 / 158,256 | the same |

A pair's soft values cost more than before because a plane now has 8 bits a value: that halves the planes, and the rows of 9 pairs need the room.

Decoding a pair takes 1,643 packets if every check is right at once, else about 2,337 and 6,346 for each pass with its check. So 64QAM has
room for 6 passes a pair on average by these numbers, not for the 12 that the sensitivities below are for. On the goggles a pass was measured at 10.1 us, not the 7.1 us that its
packets make. If all of this is slower by the same 1.42, which is a guess, 4 passes are left at 64QAM.

A second try costs the block's symbols, its pairs' soft values and their decoding. If all four blocks need it at 64QAM with one port, 16,600 packets are left for
each decoding, which is 2 passes. At QPSK 65,700 are left, which is 9 passes.

Not counted here: the host's angles, taking samples out of the ring, finding the burst, DMA. The image's numbers below have them, but for the angles.

More antennas are not written. `row`, `follow`, `channel` and the phase sums would run once for each: about 0.83 million packets more a burst for each antenna, and
168,960 bytes of rows, which do not fit in DMEM beside the present ones.

## The image

`dsp/ceva/build_avatar_dsp.py` puts one program together, 66,240 bytes, for all three modulations and both layouts. It looks at its mailbox, does the job whose number is
there, and sets the number back to 0. `include/avatar_dsp_map.h` is made with it and has all addresses for the AP and the host.

| Job | What it does |
|---|---|
| `KINDS` | Fetches the list of planes for a modulation, 9,216 bytes |
| `START` | Fetches 2048 samples of the start signal: size, offset, carrier, first half of the sum |
| `RESPOND` | The second half, a transform of 1024, and the impulse responses for a carrier 21.875 kHz lower, right and higher |
| `ROW` | Fetches a symbol's samples, `row`, and `follow` if there is an earlier symbol to compare with |
| `FOLLOW` | `follow` alone, for the first symbols |
| `CHANNEL1`, `CHANNEL2` | `channel` with its phase sums, one and two ports |
| `SOFT1`, `SOFT2` | `soft` |
| `PAIR` | Fetches a pair's table, `pair`, and writes the words to shared memory |

**From the ring to the DSP.** The DSP fetches the samples itself: 16,400 bytes a symbol out of the 8 bytes a sample that the ring has, in two pieces over the ring's end. Then it takes its
antenna's words, or its half of them at 8 bits. Neither the AP nor Linux copies them, but for 8,640 samples in which the AP looks for the start signal.

**A pair's words.** 384 bytes: a vector whose first two words are the checks that fail, 16 bits for each code word, and the passes; then five vectors of data bits, not descrambled.
`service/avatar_dsp.c` makes data bytes of them, and says how they lie.

**Shared memory.** Constants `dsp_*` in `contract.json`:

| From | Bytes | What |
|---|---|---|
| 0x73200000 | 470,016 | lists of planes and tables of pairs for all modulations and layouts, made on the A55 at each start (`avatar_dsp_tables()`) |
| 0x73290000 | 129,440 | the image |
| 0x733A4000 | 4,096 | boot program, and at the end lengths and sums of all three |
| 0x732C4000, 0x732D4000 | 40,960 each | words of eight blocks, four in each, behind the buffers for samples |

The loader stages the first three. The AP checks the sums and starts the DSP when a plan asks for it the first time, never before, and once only. A DSP that stops answering is not
reset, because upstream's notes warn of a reset under a running DMA; it stays off until the next load.

## The schedule

`dsp/m7/avatar_engine.h` runs on the AP's M7 beside its USB work, in small steps that never wait. It finds the start signal within 1024 samples of its place, gives `START` and `RESPOND`, and
then rows by turns with the rest, so that the angles for the next row are done while the DSP is at something else. A block's pairs are over before the next block's soft values take their place.

What happens when time runs short, in this order:

1. Each pair gets its share of the time left until 2048 samples before the next window, as passes, or up to 4 passes if all later pairs can still be looked at once then.
2. A pair for which there is no pass is dropped, and the block's record says so (`DROPPED`).
3. If the ring has come round to a row's samples, or the next window is about to begin, the rest of the burst is given up (`LATE`). Its blocks are still sent, with no words called right.
4. If a job does not end within 4 ms, the DSP counts as dead. The samples go on.

The ring is never stopped, and nothing waits for the DSP. The next window begins at its time in all cases.

## Time

**The simulator's packets with DMA** at upstream's rates (2.25 GB/s in, 3.3 out), one antenna of an 8-bit ring, one burst:

| | QPSK | 16QAM | 64QAM |
|---|---|---|---|
| 50 symbols, one port | 1,330,900 | 1,380,800 | 1,446,600 |
| of a burst | 22 % | 23 % | 24 % |
| 50 symbols, two ports | 1,411,100 | 1,460,800 | 1,526,400 |
| of a burst | 24 % | 25 % | 26 % |
| pairs without a pass, 9,881 each | 316,200 | 632,400 | 948,600 |
| each pass of a pair | 6,346 | 6,346 | 6,346 |
| DMA in / out, KB | 967 / 12 | 1,115 / 25 | 1,262 / 37 |

A symbol's DMA takes 6,276 of these packets. The program waits for it, about 314,000 packets a burst.

**The whole schedule**, the AP's own code with the DSP in the simulator. Every job takes 1.42 times its packets, as upstream measured for the decoder; that this holds for the other
jobs is a guess. The AP is taken to need 0.6 ms to find the start signal and 22 us for a row's angles, also guesses. One antenna that gets both ports. "Done" is the last block, behind the burst's end;
the next burst begins 1.84 ms after it.

| Signal | DSP busy | Done | Words right |
|---|---|---|---|
| QPSK, one port, 14 dB | 40 % | 0.26 ms | all 64 |
| QPSK, one port, 3.5 dB | 58 % | 0.61 ms | all 64, 114 passes |
| QPSK, two ports, 14 dB | 43 % | 0.37 ms | all 64 |
| 16QAM, one port, 20 dB | 50 % | 0.40 ms | all 128 |
| 64QAM, one port, 28 dB | 62 % | 0.65 ms | all 192 |
| 64QAM, two ports, 28 dB, clock 3 ppm off | 62 % | 0.93 ms | all 192 |
| **64QAM, two ports, 28 dB, clock 20 ppm off** | 72 % | 1.47 ms | **164 of 192; the C receiver has all** |
| 64QAM, one port, 22 dB, a DSP 1.6 times slower still | 81 % | 1.5 ms | 70 and 72 of 192 |
| QPSK, 9 dB, a DSP 3 times slower still | 81 % | 1.5 ms | 6 of 64 |

So by these numbers QPSK and 16QAM fit with room, and 64QAM fits if words need few passes. The bold row is a first burst: the
follower has not yet found the sender's clock in the first block, whose words then need 4 passes, and there is no time for that. **The next bursts begin with the clock of the last one that had a
right word** (`eng_learn()`), so this happens once. In `walk_dsp_test`, 16 bursts at 40 ppm had 1447 of 3072 words without it and 2972 with it. What stays short of time is in `docs/sitl.md`.

**The carrier.** `RESPOND` sees 33 kHz to either side. After 4 bursts in a row without a start signal, or at once if none was ever read, the AP looks 3 steps higher in the next burst, then 3 lower,
then in the middle again. So it finds what the C receiver finds, to 76 kHz, one or two bursts later.

## Checks of the image

`build_avatar_dsp.py --check` boots the image with its own loader into memory full of noise and goes through the mailbox only. DMA takes time in it, and leaves nonsense in its place until it is done.

* **Every job against the C receiver:** three modulations, one and two ports, a silent port, 8 and 16 bits, all antennas, windows over the ring's end. Each row, channel, tone, sum and soft value is the same number; the words are the ones sent.
* **The schedule:** the AP's code decides what runs, and a job gets the samples that the ring has at that time. Start, carrier, scale and offset are the C receiver's numbers, words that are called right are the
  ones sent, and where time suffices none is missing that C has. While a job runs, the words that the AP may write meanwhile are made nonsense: no job reads or changes them.
* The files in `assets/` and the header are the ones this source makes.

It takes some minutes; `test/host-tests.sh` does a part (`--check some`). `walk_dsp_test` and `walk_link_test` run the whole AP firmware with a model of the DSP that uses the C receiver's sums
(`docs/link.md`).

## Questions for the hardware: the DSP

Nothing of this has run on goggles. First a recording without `--dsp`, then one with it (`docs/walkiq.md`), at a strong signal and QPSK, then `walksnail_view compare FILE -v`. On a PC the
same samples also go through `tools/walkiq.py` and the checker, so a fault can be told from a bad signal.

| # | Question | How to see it | If not |
|---|---|---|---|
| D1 | Is all in place, and does the DSP start? | `join`: "DSP runs". "has no program": lengths or sums are wrong, so staging failed or the memory is in use. "does not answer": no magic word in three tries | read the three regions back with command 2 and compare; clock and reset steps in `ap_dsp.h` |
| D2 | Does starting it disturb the radio? | `compare` shows windows before and after; `info`: no gaps but the one at its start, gain and power as without | start it before the ring runs |
| D3 | Does the DSP get the samples that the ring has? | `compare`: "the same lock" and words right. "LOCK DIFFERS" with good words only in C: START fetched something else | `ENG_RING_READY` larger, if the DSP sees memory later than the AP; then the address parts in `eng_window()` |
| D4 | Are the sums right on the chip? | `compare`: 0 DIFFERENT, and "only in C" no more than "had no turn". The same lock but no words: a row, channel or soft value is wrong | run one job at a time; `required_distance()` for mixes nobody has measured |
| D5 | How much slower is it than the simulator? | samples after the burst's end, against "Done" above (22,400 a ms); flags 2 and 4 | the constants `ENG_*` in `avatar_engine.h`; fewer passes |
| D6 | How long does the AP take to find a burst? | "cycles to find a burst": below 250,000 is what was assumed (0.6 ms at 416 MHz) | search fewer places, copy fewer samples |
| D7 | Does decoding disturb the samples that go to the host, or the other way round? | `cut`, `skipped` and tail word 5 with and without `--dsp` | words only, as `join` does |
| D8 | Do the regions stay as they were for minutes? | `compare` over a recording of some minutes: words do not get fewer toward its end | other regions |
| D9 | Does the radio reset or run hot with the DSP at work? | a recording of 10 minutes; upstream saw resets under load in a trial | fewer passes, a lower clock |
| D10 | Do the words make a picture? | `join`: words right near all, "lost" 0, video | `compare` first |

## Sensitivity, before and after

The SNR of a carrier at which 1 code word in 100 is lost, in dB. Made by hand with the cases of `test/avatar_sens.c`: 24 bursts a point, steps of 0.25 dB, the same samples for all
columns, 12 passes. **No test checks this table.** "After" is the C receiver with `limit` 127 and one antenna, to which the DSP is equal bit for bit. It finds time and carrier itself; the version
before was told them.

| Case | Channel known | Before | After | After, bad blocks again | C receiver, no limit |
|---|---|---|---|---|---|
| QPSK, one port | 1.83 | 2.28 | 2.16 | 2.16 | 2.15 |
| 16QAM, one port | 7.25 | 7.56 | 7.58 | 7.58 | 7.53 |
| 64QAM, one port | 11.80 | 12.15 | 12.12 | 12.11 | 12.11 |
| QPSK, two ports | 1.83 | 3.00 | 2.57 | 2.57 | 2.55 |
| 64QAM, two ports | 11.79 | 12.74 | 12.36 | 12.36 | 12.35 |
| Echo 0.7 at 40 samples, QPSK | 3.09 | 3.61 | 3.55 | 3.55 | 3.50 |
| Echo 0.5 at 40 samples, 64QAM | 12.75 | 13.34 | 13.18 | 13.17 | 13.17 |
| Moving, 200 Hz, QPSK | 2.61 | 3.44 | 3.01 | 3.01 | 2.97 |
| Moving, 200 Hz, 64QAM | 12.72 | 15.53 | 13.40 | 13.32 | 13.40 |
| Moving, 200 Hz, 64QAM, two ports | 12.80 | not at 26 | 18.81 | 14.40 | 18.80 |
| Moving, 1000 Hz, QPSK | 2.67 | 4.81 | 4.46 | 3.65 | 4.39 |
| Moving, 1000 Hz, QPSK, two ports | 2.84 | 6.54 | 6.00 | 5.24 | 5.91 |
| Moving, 1000 Hz, 64QAM | 13.19 | not at 30 | not at 30 | 14.37 | not at 30 |

So the second try over 3 symbols is what makes 64QAM work in fast flight. The column "again" counts it as always done; at 64QAM the DSP has the time for it in some
blocks only, see above.

## Memory

DMEM addresses of the check's layout (`Memory` in `avatar_front.py`), up to 0x7D000. The transform also uses 0x7E400 to 0x7E7FF.

| From | Bytes | Lasts | What |
|---|---|---|---|
| 0x001C0 | 24 | | cells |
| 0x00200 | 1,216 | symbol | job, its results, carrier's and delay's turns |
| 0x006C0 | 29,440 | layout | signs, two rows of pilot masks, the filter's weights |
| 0x079C0 | 12,416 | always | the transform's twiddles |
| 0x0AA40 | 9,216 | modulation | which plane |
| 0x0CE40 | 656 | always | decoder's list |
| 0x0D100 | 35,200 | symbol | two channels of two ports, and one of zeros |
| 0x15A80 | 100,864 | a block's symbols | samples, scratch, bins, turns, grid, equalised tones, soft bits |
| 0x15A80 | 100,736 | a block's pairs | decoder 72,448, two tables 9,216, addresses 9,344, pair's soft values 9,344, result 384 |
| 0x2E400 | 168,960 | burst | 24 rows in a ring |
| 0x57800 | 42,240 a kind | block | planes |

| | Planes | End of a block's memory | Left |
|---|---|---|---|
| QPSK | 42,240 | 0x61D00 | 111,360 |
| 16QAM | 84,480 | 0x6C200 | 69,120 |
| 64QAM | 126,720 | 0x76700 | 26,880 |

24 rows are enough: a block's 12, and with two ports 2 before it and the 9 after it that were made for its last pair. While a block's pairs are at work, the next one's samples have
to wait in the ring of the receiver, which holds 19.4 symbols (`rxdfe_door2_ring_words`).

The programs take 34,336 bytes of program memory for one port and 48,288 for two, decoder and transform included.

## What the check proves

`avatar_front.py` runs whole bursts through the simulator, in the order in which they come on air, and compares with `service/avatar_rx.c` after each step: rows, follower's sums, channel,
phase sums, equalised tones, gain, and a pair's soft values. The pairs then go through the decoder to the bits that were sent. The cases have echoes, Doppler, offset and fades,
either port silent, and blocks done again over 3 symbols; there are also noise up to full scale, silence, holes and an empty header. The ten QAM vectors beside `PROTOCOL.md`, three
of them from the reference's own generator, come out with the bytes expected: all blocks in C and the first in the simulator. The decoder corrects no bit in nine of them. In `64qam_1port`
one bit of 442,368 is so near its border that the samples' scale decides; the check allows that one.

`avatar_front_test` has a sender of its own, written from `PROTOCOL.md`: also the bits' places [7] are worked out there and not taken from the code under test. It compares every
bit's cell with them, the window and the tones with a transform in floating point, and the filter's weights with those in C. Then it needs every code word of every burst: 18 bursts,
24 with a fade that takes 13 dB with the echo's help, holes, and four kinds of bad header. `avatar_front_test sweep` compares with a receiver that knows the channel.

Fifteen errors put into tables, C code and programs one at a time (interleaver, bit order, window, filter, halves, borders, the burst's end, silent port, rounding) were all found.

## Where the instructions' behaviour comes from

No encoding and no behaviour was added for this. All instructions are ones that upstream's programs use, by the functions of `dsp/ceva/sdk/ceva_asm.py`:

| Operation | Source |
|---|---|
| 64 bytes from any address that divides by 4 | `enc_vlddw`; `stride0 = 0x0C` in `enc_vec_init`. The Open8030 program reads its signs and channel so |
| Vector store | `enc_vstdw`, stock PMEM 0x01d36. Only to multiples of 64: `Aligned` in upstream's `build_fpvos_burst.py` (in the history) |
| 16 complex products, >> 15 | `enc_va_vmpyxp`; shift mode as set there (`vps0` = 1, `vmsn0` = 3). That it rounds down and wraps is as in `ceva_sim.py` |
| Sums, and, xor | `enc_vb_alu`, stock PMEM 0x0b362 and 0x138a0; `enc_va_add16`, run on Goggles 3 on 2026-12-25 |
| Least, largest | `enc_vb_minmax`, run on Goggles 3 on 2026-12-25 |
| Shifts | `enc_vb_vshiftw`; `enc_vb_vshift`, stock PMEM 0x138a8 |
| Constants | `enc_vb_vmovi` 0x12bd8, `enc_vb_vfill` 0x13852, `enc_vb_vmova_a0_vc0` 0x11f46 |
| Distances between packets | `required_distance()` in `ceva_sim.py`, with the dates of what was measured; the simulator stops at one that is too short |
| Packets | `bundle_vliw()`; order by `ldpc_kernel.Sched` |

## What the simulator does not know

* **Waits for memory.** Two accesses to one bank, or a full bus. That is most of the factor 1.42 above.
* **DMA.** There is none in this check: tables and samples are put in place. The image's check has a model of it, with upstream's rates.
* **Alignment.** It would store a vector anywhere. The check has its own assertion for that.
* **Short loops.** A body of 8 bytes went round once only on the goggles. Here every body has at least 16, by an assertion.
* **Calls in calls.** They destroy the return address on the chip. Asserted too.
* **Loads beside vector operations.** One case of `ldw` on LS1 did not work on the chip (`emit_high()` in `build_fpvos_burst.py`, in the history). The gather has such loads, but beside scalar ones only.
* **Wrong distances that nobody has measured.** Two entries of `required_distance()` were found on the goggles only, after code had passed here. The mixes of products,
  sums and stores in the new loops are new, so the first run on the chip should compare each step's rows with the C code.
* **Interrupts,** and other modes of the vector units than the one set at the start.
