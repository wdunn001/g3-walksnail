# The whole Walksnail path in software

`test/sitl/` runs everything from an H.265 file to an H.265 file, without hardware. **Everything on the air side is our own model.** What it cannot show is at the end.

```text
sitl_vtx.c    a virtual Avatar transmitter: H.265, OSD and status in blocks, four a burst, one burst each 7163.055 us     docs/avatar/PROTOCOL.md
sitl_air.c    the air and the front end, at 22.4 MS/s, for four antennas
sitl_l1c.c    the L1C's firmware with its gain control   }  the real programs, on plain memory
walk_radio_sim.h  the AP's firmware, ring, timer, USB    }
sitl_walk.c   the host: walk_link.c, walk_track.c, the receiver, walk_pipeline.c. Compares what comes out with what went in
sitl_stage.c  which decoder: ours in C, or any program behind a pipe
```

Time is simulated and everything random comes from one seed, so the same options give the same run. Nothing here sends anything, and none of it is in the mod's build.

## See it

Needed: `cc`, `ffmpeg` with x264, Python. From the repository's directory, with the checkout of tinkerglass at `./tinkerglass`:

```sh
sh test/sitl/build.sh /tmp/sitl
sh test/sitl/video.sh /tmp/in.h265                 # a test picture; or: video.sh /tmp/in.h265 MY_FLIGHT.mp4 20
python3 test/sitl/watch.py /tmp/sitl /tmp/in.h265 /tmp/out.mp4 bursts=1400 3:snr=2 4:snr=25 6:snr=-30 6.5:snr=25
ffplay /tmp/out.mp4                                # or any player
```

`out.mp4` has the camera's picture on the left and what the goggles would show on the right, at the same moment, with the OSD. Any scenario's name works in place of the options:
`watch.py /tmp/sitl /tmp/in.h265 /tmp/out.mp4 gone-often`.

Options are `NAME=VALUE`, or `SECONDS:NAME=VALUE` for a change during the run. `sitl.h` explains each. The usual run: QPSK, 25 dB, two antennas, 3 s.

## Check it

```sh
python3 test/sitl/vtx_test.py /tmp/sitl/sitl_wave                                    # the transmitter's waveform against the reference's signals
python3 test/sitl/run.py /tmp/sitl /tmp/in.h265 --seeds=2                            # scenarios.txt
python3 test/sitl/run.py /tmp/sitl /tmp/in.h265 --file=test/sitl/limits.txt          # where it stops
python3 test/sitl/run.py /tmp/sitl /tmp/in.h265 --file=test/sitl/long.txt            # up to a minute on air each
python3 test/sitl/run.py /tmp/sitl /tmp/in.h265 --soak=16                            # 25 s each of random changes
```

`test/host-tests.sh` runs the first one, `short.txt` and `short-dsp.txt`. In every run these must hold: no code word that is called right and is wrong, no NAL unit and no OSD screen that nobody sent, nothing
twice. Pictures joined over a loss (`torn`) and NAL units with another transmitter's words (`foreign_nals`) are only counted. "Identical" also means that the output is the source byte for byte, and that ffmpeg decodes each picture and finds the MD5 that x265 put in.

## What the transmitter was compared with

`vtx_test.py` makes bursts with the same content as the eight vectors that come from the reference project's own programs (`docs/avatar/vectors/ref_*`) and correlates them symbol by
symbol: at least 0.9998 in the five BPSK vectors, start signal and header shape included. The three QAM vectors were sent through an echo; behind one short filter for the whole burst, 0.997.
The reference has no published video of a real transmitter, so its signals too are calculated ones.

## Errors found

Each was fixed with a test that failed before.

| Error | What it did | Test |
|---|---|---|
| **The start signal's signs were wrong** for all carriers below the centre: in `PROTOCOL.md`, model, receiver and test signals alike | Bursts were found all the same, but half of the peak was lost. The peak is now 864 times the mean in place of 436. Our own tests could not see it, only the reference's signals could. The vectors of our own model were made anew in their start signal | `avatar_rx_test`, `vtx_test.py` |
| Loss before a whole key picture made it count as damaged | Video began up to 1 s late at each start, because the first burst is often cut | `avatar_stream_test` `test_joined` |
| Every 14th burst is empty and repeats the last block's number. If that block had been lost, the empty one took its place | A loss went unnoticed, and a damaged NAL unit could get out | `test_empty_burst` |
| Block numbers start again after 256 blocks, 0.46 s | After a gap of about that length up to 16 blocks were thrown away as repeats, and the stream went on over the gap as if nothing were missing | `test_long_gap` |
| Carriers more than 33 kHz off were not read | No video at 60 kHz, which is 10 ppm at 5.8 GHz. The limit is now 76 kHz | `avatar_receiver_test` |
| **When the DSP took over or gave back, the link sent the radio the old plan's place.** The timer wraps at 1024 ms, so a place more than 512 ms old was taken for one still to come | Windows missing for up to half a second at each such change, on goggles too | `walk_dsp_test` "the link, later" |
| The DSP's engine forgot the sender's clock after each burst | 64QAM from two ports: 5 pictures of 63 whole at 20 ppm, 1 at 40 ppm. With the clock carried over: all | `walk_dsp_test`, `short-dsp.txt` |
| The DSP's engine did not lock to a carrier 35 kHz off or more | No word at all. It now looks in three places within the same burst, to 76 kHz | `walk_dsp_test` |
| The DSP's blocks went into the stream one by one | The errors about empty bursts and long gaps were still there on that path | `avatar_dsp_path_test` |

## Results

The source is 6 s of 720p60, repeated. The DSP is the model described below. It decodes one antenna; the C receiver has two or four.

| `scenarios.txt`, 78 runs | C receiver | DSP |
|---|---|---|
| As demanded | 77 | 73 |
| Clean, all modulations, one and two ports | identical, first picture 0.01 to 0.03 s after the camera's, delay about 10 ms (18 with BPSK) without decoding time | the same, 10 to 11 ms |
| 64QAM, two ports, 20 ppm | identical | identical; 4 % of words had no time, see below |
| Clocks 40 ppm, carrier 60 kHz, clipping, DC, half the calls missed | identical | identical |
| Signal gone for 0.02 to 1 s | video again 0.02 to 0.04 s after it. Until the next key picture its pictures refer to missing ones, and ffmpeg complains | the same |
| `rates`: a new modulation each second | identical | **429 of 449 pictures:** 8 windows pass before the link asks for samples again |
| `echo-late`: a strong echo at the end of the prefix | whole with two antennas. With one: no picture, 10 % of words lost | **nearly nothing** |
| `moving-1000`: an echo with 500 Hz of Doppler | whole, with one antenna too | **20 of 157 pictures whole**, 10 % of words lost |
| `fading-hard` | identical, with one antenna too | 33 of 157 whole, 5 % of words lost (passes: half is demanded of the time after the first) |
| QPSK at 3 dB | identical | 150 of 157; with four antennas to choose from 152, which fails |
| `carrier-beside`: a tone at -10 dB in the channel | **no picture**, 20 % of words lost; at -14 dB all is well | **no use either** |

Four scenarios ask only that nothing false comes out, and show nothing usable with the C receiver: `wifi-loud`, `other-vtx-louder`, `usb-slow`, `snr--6-nothing-false`.

**One minute and 36 s runs (`long.txt`, C):** all six pass. 60 s of 16QAM: 8405 of 8408 bursts, 3587 of 3587 pictures identical. A change of modulation every few seconds: the same. 0.5 % of bursts lost and 5 % of calls missed: 3570 of 3586. Fading: 2121 of 2126.

**Random runs (`--soak=16`, 25 s each):** video was back at the end in all 16, with C and with the DSP. One run fails with C, `soak-11`: 25 NAL units came
out twice, while a second transmitter 10 dB weaker was on the channel. Three seeds of that stretch without the second transmitter have none.

**Where it stops (`limits.txt`, 46 runs, C, one antenna; made before the DSP was merged):**

| | Whole | Not whole |
|---|---|---|
| QPSK / 16QAM / 64QAM | 2.5 / 9 / 13 dB | 2 / 8 / 12 dB |
| Tone in the channel | -14 dB | -10 dB |
| Another VTX on the channel | 4 dB weaker | 6 dB louder |
| USB, two antennas / four, 8 bits | 80 / 160 MB/s | 70 / 140 MB/s |
| Host's time for a window | 7 ms | 8 ms |

A block does not say who sent it. With two transmitters on one channel, blocks of the other can be taken in if their numbers happen to fit. Parts of the video may then be missing or come twice.
**Not fixed.**

## The simulated DSP as decoder

With `dsp=1` the AP's real firmware drives a DSP: the C receiver finds out how the signal is made, then the DSP takes over. There are two:

* **A model** (`test/avatar_dsp_model.h`): the AP's schedule is the real one, the sums are the C receiver's, a job takes the packets that the simulator counted. As fast to run as the C receiver.
* **The real program**, `assets/avatar_dsp.bin`, started by its own loader in upstream's simulator: `--dsp='python3 test/sitl/sitl_dsp.py'`. About a minute and more for each burst.

| Real program, one antenna | Bursts by the DSP | Words right: program / model | Video |
|---|---|---|---|
| QPSK, 25 dB | 58 | 3712 / 3712 of 3712 | 25 of 25 pictures |
| 64QAM, 28 dB, 20 ppm | 29 | 5568 / 5568 of 5568 | 13 of 13 |
| 64QAM, two ports, 28 dB, 20 ppm | 23 | 4088 / 4226 of 4416 | 10 of 10 |
| 16QAM, 25 dB | 22 | all / all of 2816 | 9 of 9 |
| 16QAM, two ports, carrier 60 kHz | 18 | all / all of 2304 | 8 of 8 |

In each the output is the model's byte for byte. The model is a little too kind with time: 7 % of words undecoded with the real program, 4 % with the model.

**What the DSP is short of:**

* **Time, with 64QAM from two ports.** The words that are left out hit no picture here, but a transmitter that fills its blocks to the end would lose some.
* **Echoes that move or come late, and fading.** It has one antenna, and does not try a failed block again with the channel from 3 symbols, as C does.
* **A change of modulation.** The header in each burst names it, but neither the AP nor the DSP reads that.

```sh
python3 test/sitl/run.py /tmp/sitl /tmp/in.h265 --set=dsp=1
/tmp/sitl/sitl_walk /tmp/in.h265 --out=/tmp/chip --dsp='python3 test/sitl/sitl_dsp.py' dsp=1 bursts=60 format=one8 answers=8
```

## Other decoders

`--decoder=pipe:COMMAND` starts a program that gets each window's samples and answers with blocks. The format is at the top of `sitl_stage.c`; `sitl_child.c` is an example of 45 lines.

## What this cannot show

* **That a real transmitter sends this.** Sender and receiver follow the same document. The start signal's error shows what that means: only signals from elsewhere found it. Those came from
  the reference project's programs, and nothing here has been compared with a recording off the air.
* **The chip.** Whether the ring runs as assumed, what USB carries, how long copying takes, how the gain control's levels fit, what tuning does. The questions in `docs/link.md` all stay open.
* **Speed.** Decoding takes no time here unless `host_ms` says so. By counted instructions the C receiver is far too slow for the goggles (`docs/link.md`).
* **The real channel.** Echoes, fading and interference are simple models with chosen numbers. A flight is not among them.
* **The goggles' decoder and display.** Pictures end at the hardware decoder's door. ffmpeg stands in for it, and it is more patient with damaged pictures.
* **How a real transmitter behaves** when it is not called, after a break or at a change of rate. Where the document is silent, `sitl_vtx.c` does something simple and says so.
