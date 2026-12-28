# Avatar front end on the DSP: formats, memory, times

`dsp/ceva/avatar_front.py` makes CEVA-XC4500 programs for stages 3 to 7 of the reference receiver, `service/avatar_rx.c` (`docs/avatar-rx.md`), bit for bit.
The input is a symbol's samples, the output a pair of code words' soft values as `dsp/ceva/avatar_ldpc.py` takes them. There is no second C receiver:
`service/avatar_front.c` only makes the DSP's tables. Numbers in brackets are sections of `PROTOCOL.md`.

It covers QPSK, 16QAM and 64QAM at rate 1/2, one and two ports, one antenna, and soft values of at most 127 (`limit` in `avatar_config`). BPSK, more antennas,
finding the burst, and finding the modulation are not in it.

Nothing here has run on the goggles. Every packet count is the simulator's.

## Programs

The host (the M7, later) does the angles with `service/avatar_fft.c`, and writes where things are into the job words (`JOB` in `avatar_front.py`).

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

**Soft values that are all 0 look right to the decoder:** that is the inverted code's word for data 0. `avatar_decode()` asks `silent()` first. On the DSP the host must do
that: a phase sum of 0, or byte 7 of the records [10.1].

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
the tables of one layout do not serve the other. They are meant to lie in SHARERAM and to come by DMA one at a time.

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

Not counted: the host's angles, taking samples out of the ring, finding the burst, DMA. By upstream's 2.25 GB/s a pair's table takes 1,700 packets and a
symbol's window 3,000, beside the other work.

More antennas are not written. `row`, `follow`, `channel` and the phase sums would run once for each: about 0.83 million packets more a burst for each antenna, and
168,960 bytes of rows, which do not fit in DMEM beside the present ones.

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
* **DMA.** There is none in this check: tables and samples are put in place.
* **Alignment.** It would store a vector anywhere. The check has its own assertion for that.
* **Short loops.** A body of 8 bytes went round once only on the goggles. Here every body has at least 16, by an assertion.
* **Calls in calls.** They destroy the return address on the chip. Asserted too.
* **Loads beside vector operations.** One case of `ldw` on LS1 did not work on the chip (`emit_high()` in `build_fpvos_burst.py`, in the history). The gather has such loads, but beside scalar ones only.
* **Wrong distances that nobody has measured.** Two entries of `required_distance()` were found on the goggles only, after code had passed here. The mixes of products,
  sums and stores in the new loops are new, so the first run on the chip should compare each step's rows with the C code.
* **Interrupts,** and other modes of the vector units than the one set at the start.
