# Walksnail Avatar air interface: facts for an independent receiver

This document describes signals and message bytes. It was written by the one person or agent allowed to read
`Fire18Parrot/AVATAR-OPENRF` (GPL-2.0-only, commit 83b0b2e). It contains no code from that project and does not describe how its
programs are built. Implementers should work from this file, the vectors beside it and the AGPL sources of this repository.
Do not open the GPL project.

**Status:** enough to write a video receiver. Not enough to send a beacon: its first 767 samples (11.1) and its bit order (11.4) have no
known rule. The header code (15), 64QAM at rate 2/3 and more are open, see section 16.

**What "tested" means here.** Nothing was tested on air, and no recording of a real VTX or real goggles was available. Two checks were made by calculation:

1. The reference decoder read QPSK, 16QAM, 64QAM and BPSK signals made from these rules. This happens when the vectors are made
   (`make_vectors.sh`, needs the GPL tools), not in the normal test run.
2. Rules written here read signals made by the reference's own generators: all four modulations, and beacons. `test_vectors.py` repeats this
   on the stored signals, and shows that changing a rule makes them unreadable.

An error that upstream shares would pass both.

## 0. How to read the source marks

| Mark | Meaning |
|---|---|
| [O] | Stated or used in AVATAR-OPENRF. The file is named. |
| [M] | AVATAR-OPENRF credits it to mh1412's `walksnail-re` notes (revision fdc98c3). Those notes have no general licence. Facts only are repeated here. Ask before publishing constants marked [M] outside the private repository. |
| [A] | The same rule or table is already in this AGPL repository from its own recordings. The file is named. Prefer this as your source. |
| [V] | Checked numerically for this document: the rule as written regenerates the reference table exactly, unless a number of exceptions is given. |
| [R] | Observed on real radio hardware by the upstream authors. Not repeated by us. |
| [F] | Upstream says it comes from reverse engineering vendor firmware. Not proven on air unless [R] is also given. |

Conventions: `K` is the signed carrier number relative to the burst centre; `floor` rounds down; `mod` is never negative;
bits in bytes are most significant first unless stated; BE and LE are big and little endian.

## 1. Overview and timing

The goggles are the timing master. They send one short beacon per frame period, and the video transmitter (VTX) sends one burst
after each beacon it hears. Without beacons the VTX stops sending video after 2 to 3 seconds. [O docs/PORTING.md] [R]

| Quantity | Value | Source |
|---|---|---|
| Frame period | 7163.055 us (about 139.6 per second) | [O PORTING.md, engine.cpp] [R] |
| Beacon start | 0 us (reference) | |
| Beacon end | 937 us | [O PORTING.md] |
| VTX start signal begins | about 1288 us (350.6 us after the beacon ends) | [O PORTING.md] [R] |
| Header symbol 0 begins | about 1471 us | same |
| Burst ends | about 6613 us | same |
| Next beacon | 7163.055 us | same |

The VTX follows the beacon in time, so a receiver that sends beacons knows where to look. The VTX carrier follows the goggles'
carrier to about 2 kHz. [R] Upstream kept beacon jitter near 1 us rms; the tolerance limit is not known.

Lengths: the burst body is 50 symbols = 115,200 samples at 22.4 MS/s = 5.143 ms. The start signal before it is 4096 samples =
182.86 us. Together 119,296 samples = 5.326 ms.

Upstream also has a transmit path that sends only the first 4.1 ms of a burst (start signal, header, blocks 0 to 2). Real goggles
accept it. [R]

## 2. Downlink numerology (20 MHz video burst)

| Item | Value |
|---|---|
| Sample rate used in this document | 22.4 MS/s |
| FFT length | 2048 |
| Cyclic prefix | 256 samples (1/8) |
| Symbol | 2304 samples = 102.857 us |
| Carrier spacing | 10.9375 kHz |
| Carriers in use | K = -864..-1 and 1..864 (1728, 18.9 MHz); K = 0 is empty |
| Per symbol | 192 pilot positions and 1536 data carriers |
| Symbols 0, 1 | header |
| Symbols 2..49 | four blocks of 12 symbols |

Sources: [M] through [O native/avatar/decoder.h]; [A docs/architecture.md] has the same family of numbers. A receiver may sample at
another rate (upstream samples at 20 MS/s and uses a matching transform); 20 MS/s still covers the 18.9 MHz.

Number all carriers in use in ascending K, 0..1727. In one symbol, the *data carrier index* counts only the 1536 data carriers in
ascending K, 0..1535. Pilot positions of both ports are skipped in this count.

## 3. Two register sequences

Both have period 2047. The index starts at 0. [M] [A service/ar8030_rx_wide.c, service/ar8030_dsp_rx.c, service/ar8030_ldpc.c: same
sequences, in places written time-reversed] [V: both equal the reference tables]

* **P (pilots):** first 11 bits `0 1 0 1 1 0 1 1 1 1 0`, then `x[n] = x[n-2] ^ x[n-3] ^ x[n-10] ^ x[n-11]`.
* **A (carrier signs):** first 11 bits `1 1 1 0 1 1 0 1 1 1 0`, then `x[n] = x[n-9] ^ x[n-11]`.

## 4. Pilots and antenna layouts

`r` is the symbol number in the burst, 0..49. `p = floor(r/2)` is the pair number.

### 4.1 Pilot positions

| Layout | Pilot carriers |
|---|---|
| One port | K mod 9 = (8 + 6r) mod 9 |
| Two ports | K mod 9 = (8 + 3p) mod 9, the same for both symbols of a pair |

K = 0 is never a pilot. There are 192 positions in each symbol.

### 4.2 Pilot values

Count the pilot positions in ascending K: m = 0..191. The pilot is `+1` if `P[(phase(r) + m) mod 2047]` is 1 and `-1` if it is 0.

* One-port layout, every r, and two-port layout, even r: `phase = 1903 + floor(682 r / 3)`.
* Two-port layout, odd r: `phase = 1903 + floor(1364 (p-1) / 3)`, minus 1 if `p mod 3 = 1`. For p = 0 the floor is of a negative
  number (-454.67 becomes -455).
* For r >= 32 add 231 in both cases.

The pilot amplitude equals the RMS amplitude of the data carriers. [M] through [O decoder.h, reply.h]; [A ar8030_rx_wide.c has the
1903 formula from own recordings]

### 4.3 Which port sends which pilot

In the two-port layout each pilot position belongs to one port, and the other port is silent there.

* Even r: port 0 has the pilots on odd K, except when `p mod 3 = 2`, then on even K.
* Odd r: the opposite.
* Port 1 always has the positions port 0 does not have.

So each port has 96 pilots per symbol, and over a pair both ports have been seen on every pilot position.

### 4.4 Two-port data (Alamouti)

For one data carrier of a pair, let `s0` be the value the block mapping gives for the even symbol and `s1` that for the odd one.

| | even symbol | odd symbol |
|---|---|---|
| Port 0 | s0 | -conj(s1) |
| Port 1 | s1 | +conj(s0) |

The carrier sign of section 5 is applied after this, each symbol with its own r. The header symbols follow the same rule.

A V2 1S VTX uses the two-port layout with only port 0 switched on. There the odd symbols are simply `-conj(s1)`, and no combining is
needed. [O decoder.h] [R] VTX models with two transmitting antennas use both ports; upstream's video receiver does not handle these, but
its BPSK reply receiver does. mh1412's recording of a two-antenna VTX decodes with this same rule. [M]

A receiver must find out which layout is in use. Correlating with the pilot values of both layouts decides it. The VTX changes the
layout with byte 15 of the beacon (section 12).

## 5. Carrier signs

After mapping, a data carrier K in symbol r is multiplied by -1 if `A[(1758 + (r mod 32) - K) mod 2047]` is 1. Pilots are not
changed by this. [M] [A: service/ar8030_ldpc.c has the same sequence for the 10 and 20 MHz links]

## 6. Modulation

M is the number of coded bits per carrier: BPSK 1, QPSK 2, 16QAM 4, 64QAM 6. Values are scaled by 1, 1/sqrt(2), 1/sqrt(10) and
1/sqrt(42) for a mean power of 1. For M > 1 the first M/2 bits set I and the last M/2 set Q, most significant first.

| 16QAM level | -3 | -1 | +1 | +3 |
|---|---|---|---|---|
| I bits | 01 | 00 | 10 | 11 |
| Q bits | 11 | 10 | 00 | 01 |

| 64QAM level | -7 | -5 | -3 | -1 | +1 | +3 | +5 | +7 |
|---|---|---|---|---|---|---|---|---|
| I bits | 011 | 010 | 000 | 001 | 101 | 100 | 110 | 111 |
| Q bits | 111 | 110 | 100 | 101 | 001 | 000 | 010 | 011 |

QPSK: I bit 1 is positive I, Q bit 1 is negative Q. BPSK: bit 1 is +1, bit 0 is -1. The Q column is the I column with the first bit
complemented. [M for 64QAM; O decoder.h for the others] [R]

The receiver can tell the modulation from the equalised data carriers without the header: `E|x|^4 / (E|x|^2)^2` is 1.0 for BPSK and
QPSK, 1.32 for 16QAM and 1.38 for 64QAM at high SNR. Noise moves all three, and the last two are close. Trying the modulations and
checking LDPC parity is safer.

## 7. Block, codewords and interleaver

A block is 12 symbols x 1536 carriers = 18,432 tones and holds 8M codewords of 2304 bits: 16 for QPSK, 32 for 16QAM, 48 for 64QAM.
Every block decodes on its own. Blocks may use different content but one burst has one modulation.

Let `u = 2304 * codeword + i` be the transmitted bit number in the block, i = 0..2303.

1. Tone number `t = floor(u / M)`; bit in the tone `M - 1 - (u mod M)`, where 0 is the most significant I bit and M-1 the least
   significant Q bit.
2. `n = 5185 t mod 18432`.
3. Symbol in the block is `floor(n / 1536)`; data carrier index is `1535 - (n mod 1536)`.
4. Bit i carries code bit `O[i mod 768] + 768 * floor(i / 768)`.

The list O has 768 entries. It is already in this repository: with `k_in_third` from `service/ar8030_ldpc.c`,
`O[i] = k_in_third[(383 + 239 i) mod 768]`. [A] [V: all 768 entries] No generating rule for `k_in_third` itself was found; it
comes from this project's own recordings, so nothing has to be copied.

[M] for 64QAM. Upstream derived the QPSK and 16QAM forms and used them on real signals [R]. [V: one rule covers all three.]
[V: the reference decoder reads QPSK, 16QAM and 64QAM bursts made with this rule.] Reference numbering of codewords inside a block may be rotated against this one. The order here is the one in which the scrambler
and the records run on.

**BPSK**, used by the first answers of a VTX and by upstream's own transmitter:

* *Single copy:* the rule above with M = 1, 8 codewords per block.
* *Two copies:* 4 codewords per block. `n = 2593 u mod 9216`, symbol `floor(n / 768)`, data carrier index `767 - (n mod 768)`; the
  same value is sent again 768 data carriers higher. Step 4 is unchanged. [O native/avatar/reply.h] [R]

## 8. LDPC code

* Rate 1/2, n = 2304, k = 1152, block size z = 96: the base matrix of IEEE 802.16e. It is in this repository as `k_base` in
  `service/ar8030_ldpc.c`. [A] [V: 1152 checks, 7296 edges, equal to the reference graph]
* Rows and columns count from 0. If the entry in block row i, block column j is a shift s >= 0, check `96 i + c` contains code bit
  `96 j + ((c + s) mod 96)`, c = 0..95.
* Code bits 0..1151 are the information bits, 1152..2303 the parity bits.
* **The inverted row:** checks 480..575 (block row 5, counting from 0) have *odd* parity. Their bits XOR to 1. All other 1056 checks
  XOR to 0. [M] [V]

This applies to code bits as defined by sections 6 and 7, with no further inversion. Equivalent view: this repository's
`ar8030_ldpc.c` says that the parity bits are sent inverted relative to the data bits. Inverting all 1152 parity bits changes the parity
of a check exactly when it contains an odd number of parity bits. Block row 5 is the only such row: it has three, because the middle entry of the weight-3
parity column is there. Use one of the two views, not both.

**Check this in a test:** if the odd row is put one block row off, a decoder still returns the right data from a clean signal, but it changes 96 correct parity bits
in every codeword to get there, and loses sensitivity. On a clean signal the received bits must satisfy all checks *before* any correction. [V]

Decoder settings that worked upstream: normalised min-sum, factor 0.8 to 0.875, 25 to 40 iterations. Only the settings are given; any
decoder will do.

## 9. Data scrambler

S has period 32767: 15 ones, then `x[n] = x[n-14] ^ x[n-15]`. [M] [A ar8030_ldpc.c, lags 14 and 15] [V]

Count the information bits of a block: `k = 1152 * codeword + bit`. The true bit is the decoded bit XOR `S[(5097 + k) mod 32767]`.
The count starts again in every block. Bits are packed into bytes most significant first, 144 bytes per codeword.

## 10. Records and content

### 10.1 Records

A descrambled block is a sequence of sub-records of 288 bytes (two codewords):

| Modulation | Sub-records | Payload of the block |
|---|---|---|
| BPSK, two copies | 2 | 560 |
| BPSK, single copy | 4 | 1120 |
| QPSK | 8 | 2240 |
| 16QAM | 16 | 4480 |
| 64QAM | 24 | 6720 |

Each sub-record starts with the same 8 header bytes, followed by 280 payload bytes:

| Byte | Content |
|---|---|
| 0 | sequence number of the block, mod 256 |
| 1..2 | number of video bytes, BE |
| 3..6 | number of user bytes times 32, BE |
| 7 | 0x5a |

Join the 280-byte parts in order. The payload is: user bytes, then video bytes, then zeros. [M] [O decoder.h] [R]

There is no checksum over video. Accept a block if all LDPC checks hold, all sub-record headers agree, byte 7 is 0x5a and the
lengths fit. A receiver can also use single good sub-records, since each has the full header.

### 10.2 Repeats

If the VTX does not hear a beacon it repeats the last four blocks, in another order, until it is called again. The rule for that order
is not known. Sort by the sequence number and drop numbers already seen. Upstream waits for up to 12 blocks before it gives a missing number up. [O] [R]

### 10.3 User area

The user area begins with `total` (u16 LE) and `length` (u16 LE), then messages:

`FF 5A 0F`, payload length (u16 LE), sum of these five bytes mod 256, payload, 16-bit sum of the payload bytes (u16 LE).
[O native/avatar/telemetry.h, video.h]

| Payload starts with | Content |
|---|---|
| `01` | 29 bytes. Byte 2: state (2 = heard a searching goggle, 3 = linked). Bytes 3..6 goggles ID, 7..10 VTX ID, both BE. The goggles ID is ffffffff while the VTX is in bind mode. Byte 1 looks like a counter; the last 18 bytes are not known. |
| `04` | Video format. After byte 0 a row of u32 LE: 0, 0, width (offset 9), height (13), frames per second (17), then others; the last u32 is a counter. The VTX sends no video until this is answered (section 12.3). |
| `20 0e` | Status, see below. |
| `20 42` | OSD: up to 172 bytes of an MSP byte stream, cut at any place. |

In messages of type `20` an inner header follows: `FF 5A 00`, command, sequence (2), length (4), sum (1), sum (2). The status data starts at
payload offset 15 with FE. Relative to that FE:

| Offset | Content |
|---|---|
| 1..2 BE | battery voltage = value x 18.162 / 1023 V |
| 3..4 BE | temperature = (4825 x value - 777000) / 10000 degrees C |
| 5..6 BE | SNR = 10 log10(value / 64) dB |
| 7 | error figure |
| 8..11 | gain values |
| 12, 13 | standby flag, armed flag |
| 33..36 BE | uplink centre frequency, kHz |
| 37..40 BE | downlink centre frequency, kHz |

### 10.4 Video

The video bytes of all blocks, joined in sequence order, are one H.265 Annex B stream. NAL units are cut at any place. [O video.h, hevc_fill.h] [R]

* 720p: 12 slices per picture, one per row of 64-pixel coding tree units (20 x 12), one reference picture, 8-bit. VPS, SPS and PPS are repeated with each key picture.
* Key pictures are IDR (NAL type 19), others type 1. A prefix SEI (39) comes before and a suffix SEI (40) after each picture.
* Modes: 720p and 1080p at 60 and 100 frames per second.
* After a lost block, drop bytes up to the next start code. Start decoding at a key picture.
* Data rate seen: about 1.3 Mbit/s at QPSK, up to about 8 Mbit/s at higher rates.

### 10.5 OSD

Join the bytes of the `20 42` messages. The result has MSP version 2 frames: `$X>`, flag 0, command 182 (u16 LE), length (u16 LE), payload,
CRC-8 (polynomial 0xD5, start 0, over flag to payload). The payload is 53, a counter, 0, then text records. [O osd.h] [F] [R]

| Byte of a text record | Content |
|---|---|
| 0 | length of the record including this byte |
| 1, 2 | row, column |
| 3 | attribute: bits 0..1 font page, bit 6 blink |
| 4.. | characters |

Each frame has the full screen, on a grid of 53 x 20. Plain MSP version 1 DisplayPort frames also occur (`$M>`, command 182) with
the usual subcommands: 0 heartbeat, 1 release, 2 clear, 3 string (row, column, attribute, text), 4 draw, 5 options (0 and 2: 30 x 16, 1: 50 x 18, 3: 60 x 22).

## 11. Uplink beacon waveform

### 11.1 Numerology

| Item | Value |
|---|---|
| Sample rate | 5.6 MS/s |
| FFT length, prefix, symbol | 512, 64, 576 samples |
| Carrier spacing | 10.9375 kHz |
| Carriers | K = -216..-1, 1..216 (432, 4.7 MHz) |
| Length | 5247 samples = 0.937 ms |
| Centre | 2.5 MHz above the channel centre |

[O beacongen.h, PORTING.md; measured on real goggles] [R]

**Timeline.** This is the only sample count used in this document, in `beacon_model.py` and in the vectors. Sample 0 is the first sample of the beacon.

| Samples | Length | Content |
|---|---|---|
| 0..510 | 511 | start pattern, section 11.3 |
| 511..766 | 256 | second pattern, section 11.3 |
| 767..1278 | 512 | training symbol, first copy, without a prefix |
| 1279..1790 | 512 | training symbol, second copy, directly after the first |
| 1791 + 576 d .. 2366 + 576 d | 576 each | data symbol d = 0..5: prefix of 64, then 512 samples |

511 + 256 + 512 + 512 + 6 x 576 = 5247. Only the six data symbols have the 576-sample form. The lengths suggest that the real signal begins one
sample earlier: 4 x 128 + 256 + 2 x 512. Upstream's samples begin at sample 0 of this table.

The FFT windows of a demodulator start at 1279 for the training symbol (767 works as well) and at 1855 + 576 d for data symbol d.

Upstream cuts the same samples differently: 63 samples and nine slots of 576. Slots 0 and 1 of that count are not symbols, only a cut through the
start and the first training copy. Slot 2 (1215..1790) begins with the last 64 samples of the first copy, which look like its prefix. Slots 3 to 8 are data symbols 0 to 5.
Both counts put every sample at the same place. [V: `test_beacon_timeline`] In the vectors, samples 0..766 are zero.

### 11.2 Training and data symbols

All are BPSK. The training symbol is known, the six data symbols carry the message. Let c = 0..431 count the carriers in ascending K. Sequence A
is that of section 3. The rules in this section were found for this document; upstream has only tables. [V]

* **Training symbol:** bit `= 1 ^ A[1443 - c]`, bit 0 is +1 and bit 1 is -1. Two carriers do not follow the rule and have the opposite sign: the last of each half, K = -1 and K = 216.
* **Signs in data symbol d**, d = 0..5: carrier K is inverted by `A[(1108 + d - K) mod 2047] ^ (d mod 2)`.
* **Fixed carriers:** K mod 9 = 6, 3, 0 for d mod 3 = 0, 1, 2, 48 per symbol. They carry bit 0 before the sign is applied. One of the 48 values of d = 2 differs from the rule in the reference table.
* No other inversion is needed if the code bits are made with the odd checks of section 11.4.
* **Rotation:** data symbol d is multiplied by j^(d+1), relative to the training symbol. Together with the `d mod 2` above, data symbols turn by -90 degrees from one to the next.

The other 384 carriers of each symbol, 2304 in all, carry 576 code bits four times. The order is in section 11.4.

### 11.3 Start of the beacon (samples 0..766)

* **0..510:** four periods of 128 samples; each is the negative of the one before, and the first lacks its first sample. So the tones are at K mod 4 = 2, from -214 to 214 (108 tones). Their amplitudes differ. No rule was found: not BPSK, not QPSK, none of the sequences here.
* **511..766:** 256 samples with energy on all even K in the band. They match neither the pattern before nor the training symbol, and none of the sequences here. Unknown.

Upstream has everything before the second training copy as a table, averaged from recordings of real goggles. From sample 767 on the rule of 11.2
replaces it: table and rule correlate with 0.99 in every stretch of 32 samples. [V]

**How to get samples 0..766 without copying:** record the owner's goggles, find each beacon by its training symbol, remove frequency offset
and phase with the training symbol, resample to one time grid and average some hundred beacons. The same was done for the 5 MHz
link in this repository (`k_short` in `service/fpvos_reply.c`). A VTX may also accept something else here; that needs a test by the owner.

### 11.4 Code and order

* **Whitening:** the 36 message bytes, most significant bit first, are 288 bits. Bit k is XORed with `S[(5097 + k) mod 32767]`, as on the downlink. [V]
* **Code:** the base matrix and check rule of section 8 with z = 24, n = 576 and shifts `floor(s / 4)`. Checks 120..143 (block row 5) are odd, the others even. [V] The code bits defined this way are the ones sent; there is no further inversion.
* **Four-copy format** (upstream sends every beacon this way, and VTX accept it [R]): count the 384 data carriers of data symbol 0 in ascending K, then data symbol 1 and so on: places 0..2303. Place p < 1152 carries information bit C[p]. Place p + 1152 carries parity bit C[p] + 288. Each value 0..287 occurs four times in C. [V]
* **Two-copy format** (real goggles use it once connected; upstream only reads it [O bdec.h]): upstream uses data symbols 0 to 2 only, 1152 places. The list N gives the code bit 0..575 of each place, and `C[p] = floor(N[p] / 2)`. With lists a, b, c of 192 entries, N is a, b, b + 288, c, c + 288, and a + 288 moved on by one place in a circle. [V] Signs as in 11.2.

**There is no known rule for C or N.** Upstream has copied tables, from recordings. They are not repeated here. C can be computed from
beacons whose message is known, because each place shows the same bit from beacon to beacon as exactly one code bit:
`beacon_model.py derive` does this. Tested with 32 beacons with random IDs from the reference tool: all 2304 places found, equal to the
reference table. [V] With recordings of real goggles, the message is known except for a few bytes (frame counter, clock, level); the IDs can be read
from the owner's devices. Information bits that never change are found through the partner place p + 1152.
Places whose code bits are alike in all recordings stay open; pairing with several VTX IDs, several channels and a
long recording give enough variety.

Taking C from the vectors here is technically possible. They are output of the GPL tool, whose table came from recordings; whether to
rely on that or on own recordings is a decision for the owner.

## 12. Beacon message, 36 bytes

[O beacongen.*, bdec.h, PORTING.md; from recordings of real goggles] [R], except where marked.

| Byte | Content |
|---|---|
| 0 | bits 0..3: which of the four blocks could not be read, one bit per block. Real goggles report about 8 bursts late. |
| 1 | 0 |
| 2 | 22 + number of element bytes (from byte 25) |
| 3 | 0x08 plus state x 64: state 1 searching, 3 connected |
| 4 | bits 3..7: frame counter mod 32; bit 0: pairing |
| 5 | bits 4..7: countdown of the handover; bits 0..3: 1 |
| 6 | 1 in handover beacons, 2 in all others, as upstream sends them. It may announce a format of section 11.4, but upstream sends the four-copy format with both values [O] |
| 7 | bits 0..2: requested rate, see below; bits 3..7: countdown of a channel change |
| 8..9 | byte 8 and bits 0..1 of byte 9: channel in MHz minus 4900. Byte 9 bits 2..3: change flags |
| 9..10 | byte 9 bits 4..7 and byte 10 bits 0..3: second channel, ff for none. Byte 10 bits 4..6: 4 (20 MHz) |
| 11..12 | level, LE, a multiple of 4. It rises from about 0x4f38 to 0x6600 over the first 95 connected beacons; 0x7e34 in the handover |
| 13..16 | `00 c0 06 00` or `00 c0 03 00`; byte 15 selects the antenna layout: 06 two ports, 03 one antenna |
| 17..20 | goggles ID, BE |
| 21..24 | VTX ID, BE, or ffffffff |
| 25.. | elements, then zeros |

Requested rate: 1 BPSK, 2 QPSK, 3 16QAM, 4 64QAM rate 1/2, 5 64QAM rate 2/3 (upstream cannot read it), 7 while searching, 4 in the
handover. A steady 2 is the safe choice. Do not change it often.

Elements: while searching `23` and a clock of 8 bytes LE in us (100000 plus 7163.055 per beacon); in the handover `04 00`; for a piece of
a command, a byte with length x 4, then up to 10 bytes, every third beacon.

### 12.1 Course of a link

1. About 150 searching beacons. The VTX scans about ten channels, so it takes 2 to 11 s until it answers.
2. The VTX answers in BPSK with message `01` in all four blocks, two copies while it hears searching beacons and one copy afterwards.
3. Handover beacons with the countdown, then connected beacons in every frame up to about number 220. After that every third frame is enough. Video starts 1.2 to 1.6 s after the first connected beacon.
4. After a lost link, be silent for 2.4 s, then search again.

Goggles that have just been switched on search with byte 15 = 06 and accept only an answer in the two-port layout. Later they use 03.

### 12.2 Binding

[O bindflow.h] [F] [R]. The VTX is in bind mode for about 120 s.

1. Searching beacons with the pairing bit, VTX ID ffffffff, byte 15 = 03. Wait up to 60 s for an answer.
2. Read the VTX ID at least 3 times over 1 s. Stop if two different VTX answer.
3. Connected beacons with the pairing bit and that ID. The VTX takes our goggles ID and restarts, silent for at least 0.7 s.
4. Searching beacons without the pairing bit, with the ID, until answered twice (up to 25 s).
5. Connected beacons without the pairing bit for at least 5 s with video. The VTX saves the binding after more than 1.5 s.

IDs seen on real units begin with 0x19 or 0x1d.

### 12.3 Commands

The only message a receiver has to send is the answer to the video format: outer frame of section 10.3 with payload `08` and the
last u32 of the `04` message. Without it there is no video.

**Never send setting commands to a VTX.** It stores them permanently and does not check them. This document leaves their numbers out on purpose.

## 13. Channels

20 MHz centres [O chanplan.h]: 5735, 5770, 5805 and 5839 MHz are in the goggles' list and proven [R]. 5695, 5700, 5745 and 5878 MHz
are extras, of which 5878 was tested by one user. 5660 and 5914 MHz exist. Modes with 10 and 40 MHz exist and are not described.

## 14. Start signal of the VTX burst

4096 samples at 22.4 MS/s: one 1024-sample symbol sent four times without a prefix, so the spacing is 21.875 kHz. BPSK on k = -432..-1, 1..432.
Its RMS equals that of the burst. The centre of the burst after it lies 21.875 kHz *below* the grid of the start signal. [O fastpkt.h, stream/tables] [R]

Rule found for this document: with c = 0..863 counting ascending k, the bit is `A[1876 - c]`. Bit 1 is +1, bit 0 is -1. The
last carrier, k = 432, has the opposite sign. The phase is that of the burst: carrier k of this grid turns with e^(j 2 pi (k + 1) 21875 t) in the burst's frame, with t = 0
at the first sample of the start signal. [V: 864 of 864, in the five vectors from the reference's own generator, `ref_link` to `ref_video`; `test/sitl/vtx_test.py` repeats it]

*Corrected 2026-12-28.* This section used to say that the bit is inverted for k < 0. The reference's signals do not have that. The receiver and our own test signals both followed the
wrong rule, so tests with own signals could not show it. A receiver with the wrong rule still finds these bursts, but its impulse response has less than half of the power in the peak.

The four equal parts give a simple detector: correlate the signal with itself 1024 samples later.

## 15. Header symbols

Symbols 0 and 1 are BPSK. Each holds 384 bits, sent four times over the 1536 data carriers in ascending order (index mod 384); bit 0 is
+1, bit 1 is -1. [O stream/burst.h] The code is not known. Upstream has only recorded headers, 40 for video in a repeating order and 72 for answers. In that order, bursts 13 and 27 have headers that announce something else than video. A real VTX does the same about every 14 bursts, and goggles
ignore video sent there; upstream sends a burst without video and with a repeated sequence number [O video.h] [V: seen in its output]. A receiver should expect such bursts. A receiver does not need the header. A transmitter that
wants to be accepted by goggles does.

## 16. Not known

* The code of the header bits, and what the header says.
* The order in which blocks are repeated.
* 64QAM at rate 2/3. Try the 2/3 code used by this repository for the higher rates first. That is a guess.
* Video from VTX models with both ports on has been decoded by mh1412, not by upstream.
* Channel changes: message fields known [F], never tried on air.
* 10 and 40 MHz modes.
* Sensitivity upstream claims from simulation: QPSK from about 1 dB, 16QAM from about 6 dB SNR; 64QAM 22 to 24 dB with an older decoder. Not measured on air by us.
