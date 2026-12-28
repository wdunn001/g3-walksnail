# Bench 2: record the VTX with the goggles

Goal: samples of the owner's Walksnail VTX in a file. The goggles only listen. Another device must keep the VTX sending: a VTX stops its
video 2 to 3 seconds after the last beacon it heard. That device is the adapter of `openrf-first-link.md`, or a pair of Avatar goggles.

Nothing here was tried on goggles. The commands were tested against a model of the radio.

## Before

- [`openrf-first-link.md`](openrf-first-link.md) works, or the VTX is bound to Avatar goggles that show its picture. Its safety list holds here too.
- Goggles 3 on firmware 01.00.1600. Do not update them. No way is known to put their firmware back from outside, and an installed mod stays.
- O4 aircraft off. While `record` runs, DJI's radio firmware is not there. It comes back at the end, also after an error; if not, restart the goggles.
- Cooling for the goggles and the VTX.
- An SD card with 1 GB free. 10 seconds of one antenna are 450 MB.

Put the VTX 2 to 5 m from the goggles, at its lowest power, and the other device further from the goggles than the VTX is.

## Record

The path of the program is that of an installed mod. In a root shell on the goggles, with the VTX on 5805 MHz (channel 25 here; 23, 24, 25 and 15 are 5735, 5770, 5805 and 5839):

```sh
W=/vendor/tinkerglass/current/mods/walksnail/bin/walksnail_view
D=/mnt/media_rw/sdcard0

$W record --channel=25 --out=$D/a0.wiq --seconds=3
```

A line a second shows windows, bursts, and what was lost. It looks for bursts in every 16th window, and some three of four windows have a start signal where it looks.

1. Look at the levels: `python3 tools/walkiq.py info a0.wiq` on the PC. Power 40 to 59 dB, hardly any values at the converter's end, whole bursts about 160,452 samples apart.
2. With the gain step from there, record at a fixed gain: `--gain=DB`, which is 45 less twice the step.
3. The other antennas: `--antenna=1`, `2`, `3`. Then `--format=pair8`, and `--format=quad8 --bursts`. These also answer how much USB carries.
4. A control: the same with the VTX off. No bursts must be found.
5. A loss of link: switch the other device off during a recording. Bursts must end 2 to 3 s later.

## Read it

```sh
python3 tools/walkiq.py bursts a0.wiq out
/tmp/avatar_iq_file -v out/a0.cf32 | head        # built by test/host-tests.sh
```

Then with the reference decoder, as in [`../walkiq.md`](../walkiq.md). And on the goggles, without the radio:

```sh
$W decode $D/a0.wiq --out=/data/local/tmp/a0.h265
```

It prints how long a window takes. More than 7163 us is expected.

## Keep

`info` of each file, `record`'s output, distances and power settings, and which device sent the beacon. Recordings hold what the camera saw, and may hold
identifiers of the VTX and of the device it is bound to: do not commit them.

The questions these recordings answer are numbered in [`../link.md`](../link.md).
