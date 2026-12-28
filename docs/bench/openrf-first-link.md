# Bench 1: first link with AVATAR-OPENRF

Goal: confirm that the Avatar VTX works with the RTL8812EU adapter using
Fire18Parrot/AVATAR-OPENRF, unchanged, on a Fedora laptop, and record its antenna layout.

AVATAR-OPENRF is GPL-2.0-only. Keep its checkout outside this repository.

Marks used below:

- **[checked]** tried on 2026-12-28 on the laptop or in a container, with no radio attached.
- **[upstream]** stated in the upstream README or docs, not tried by us.
- **[unverified]** not stated or not testable without hardware.

Nothing has been run against a radio or a VTX yet.

## Before you start

**Binding transmits, and so does running the link.** The adapter imitates goggles from the moment
you press **Start binding** (under **Bind a VTX**), and from **Start** until **Stop** [upstream].
Everything in this list applies before you press either button.

- Put an antenna or a 50 ohm load on every antenna port of the adapter and the VTX before
  applying power.
- Run a fan on the VTX the whole time it is powered.
- Check that you may transmit on 5.8 GHz where you are. The radio packets are 40 MHz wide
  around the selected channel [upstream], so look at the whole width, for binding too. No local
  rules have been checked for this document.
- Only your own VTX. Nobody flying nearby. Props off if the VTX is on an aircraft.
- Do not change any VTX setting. The VTX stores settings permanently and does not check the
  values [upstream]. In the window, leave every VTX slider and menu alone (picture size, VTX
  power, standby, scene, exposure and the rest). Do not use `live -x`, and do not type commands
  into the terminal version.
- **Binding changes the VTX.** A VTX remembers one pair of goggles [upstream]. After binding to
  this program it no longer answers any Avatar goggles until you bind it to them again.
- Do not build or run `avatar-stream`. It sends continuously, 80 MHz wide [upstream]. The steps
  below leave it out.

## Channel and adapter power

| | |
|---|---|
| Default channel | 5839 MHz [checked: the status line of our build] |
| Other listed channels | 5735, 5770, 5805 MHz [upstream]. Leave "Extra channels" off |
| Default adapter power | Lowest. The Android app starts there [upstream]. The Linux window has an "Adapter power: lowest" setting, and both Linux programs refuse to send if the adapter rejects its lowest power [checked: messages in our build]. That the Linux programs also start at lowest is inferred |
| Output in mW or dBm | Unknown [unverified]. "Lowest" is a chip setting, and the adapter may have its own amplifier |

Leave adapter power at lowest.

## Does sending work on this adapter?

Upstream says yes: RTL8812EU, USB ID `0bda:a81a`, sends and receives, tested with an Avatar V2 1S
and a V2 HD kit [upstream]. We have not tried it. Check your adapter's ID:

```
lsusb | grep -i 0bda
```

If it is a bare module rather than a USB stick, make sure its 5 V supply is adequate [unverified].

## Driver and firmware

- No kernel driver is wanted. The program talks to the adapter over USB itself.
- Fedora 44 with kernel 7.3.11 has no module that claims `0bda:a81a` [checked on the laptop], so
  there should be nothing to unbind. Confirm after plugging in:

  ```
  lsusb -t
  ```

  The adapter's lines should show `Driver=[none]` or no driver name. If an add-on Realtek driver
  you installed earlier has claimed it, unload it with `sudo modprobe -r <name>`.
- No firmware file to install. The adapter firmware is compiled into the program from the
  `devourer` submodule [checked: build log].

## Build

Build and run inside an Ubuntu 24.04 toolbox. This installs no packages on Fedora itself, and it
matters for video: Fedora's own `ffmpeg` on this laptop lists no HEVC decoder [checked], so a
window built natively would likely show no picture.

```
git clone ssh://forgejo-mz/fire18parrot-ref/AVATAR-OPENRF.git ~/dev/openrf-bench
cd ~/dev/openrf-bench
git checkout 83b0b2e
git submodule update --init third_party/devourer     # fetched from GitHub

toolbox create --distro ubuntu --release 24.04 openrf
toolbox enter openrf
```

Inside the toolbox:

```
sudo apt update
sudo apt install g++ cmake pkg-config libusb-1.0-0-dev python3 \
    qt6-base-dev qt6-wayland libavcodec-dev libavutil-dev libgl-dev
cd ~/dev/openrf-bench
cmake -S pc -B build-pc
cmake --build build-pc -j4
```

Keep `-j4`; an unlimited build can exhaust the laptop.

CMake should print `x265 or fftw3f not found: without avatar-stream`. That is intended. It must
**not** print `without the desktop window`. The result is `build-pc/avatar-openrx-gui` and
`build-pc/live`.

[checked]: this package list builds both programs in a plain `ubuntu:24.04` container, whose
`ffmpeg` has an HEVC decoder. Only the `devourer` submodule is needed (checked in the Debian
build image). [unverified]: the toolbox image itself, the window on your display, and USB access
from inside the toolbox. Some compiler warnings from `devourer` are normal.

## USB access

On the Fedora host, not in the toolbox. This rule lives in `/run`, so a reboot removes it:

```
sudo mkdir -p /run/udev/rules.d
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="0bda", ATTR{idProduct}=="a81a", TAG+="uaccess"' \
    | sudo tee /run/udev/rules.d/60-openrf-bench.rules
sudo udevadm control --reload
```

Then unplug the adapter and plug it in again. Do not run the program with `sudo`. If the window
offers to allow USB access, decline: that writes a permanent rule under `/etc`.

## Run

Use path A. Path B is only for someone who owns Walksnail Avatar goggles that are already bound to
this VTX. DJI Goggles 3 are not Avatar goggles and cannot be used for path B.

Start the window (this is the same for both paths):

```
mkdir -p ~/openrf-bench-results
toolbox run -c openrf ~/dev/openrf-bench/build-pc/avatar-openrx-gui \
    --assets ~/dev/openrf-bench/app/src/main/assets 2>&1 | tee ~/openrf-bench-results/window.log
```

### Path A: bind the VTX (no Avatar goggles)

This transmits, and it replaces the VTX's stored pairing. Read **Before you start** first.

1. Check that you may transmit on the selected channel (5839 MHz unless you changed it).
2. Fit antennas or 50 ohm loads on every port of the adapter and the VTX. Then start the fan on
   the VTX.
3. Keep any Avatar goggles off. Put the adapter 1 to 2 m from the VTX (our suggestion). Power the
   VTX.
4. In the window, choose **Bind a VTX**, then **Start binding**. The adapter may need about 40
   seconds to start. Press the bind button on the VTX only when the window says so.

### Path B: use your Avatar goggles' ID

This leaves the VTX's binding as it is. Reading the ID only listens; **Start** afterwards
transmits.

1. Check that you may transmit on the channel your goggles use.
2. Fit antennas or 50 ohm loads on every port of the adapter and the VTX, and on the goggles. Then
   start the fan on the VTX.
3. Switch the goggles and the VTX **on** and wait for the picture in the goggles.
4. In the window, choose **Use my goggles' ID**. It listens and sends nothing.
5. When it reports your goggles and VTX, **switch the goggles off** before pressing **Start**.

### Both paths, once linked

1. With all goggles off, press **Start** and wait about 40 seconds.
2. Press **F3** for receiver details, **Ctrl+R** to record.
3. After about five minutes, stop recording, press **Stop**, close the window, then power off the
   VTX. The VTX stops video 2 to 3 s after the adapter stops calling.

If it does not link: switch the VTX off and on and repeat your path. Then try the other listed channels
[unverified: we do not know which channel your VTX is on, or whether binding depends on it].
Do not raise adapter power as a first step, and do not change VTX settings.

## What to record

Put everything in `~/openrf-bench-results/`. Do not publish it or commit it: logs and settings
files can contain your VTX and goggles IDs.

- VTX model, firmware version if printed on it or its box, and photos of the VTX with antennas.
- Number of antenna connectors on the VTX and how many had antennas.
- Adapter make and model, number of antenna ports, antennas used and their orientation.
- A recording of at least one minute (the window says where it saved the file).
- Screenshots of the F3 receiver details, including anything about antennas, layout or signal.
- `window.log`. Whether the window writes status lines there is [unverified].
- Channel, picture size and frame rate shown, adapter power, distance, time to first picture,
  dropouts.

**Antenna layout.** Both adapter antennas receive. What we want is whether the VTX sends as a
one-antenna or two-antenna unit. Upstream notes that a one-antenna V2 1S uses the two-antenna
signal layout with one antenna silent [upstream], so record both the physical count and what the
software reports. The programs have a `layout` value in their status data, but its meaning is
undocumented [unverified]. Do not remove a VTX antenna to find out.

## Restore

1. Press **Stop**, close the window, unplug the adapter. Its loaded programs are held in RAM and
   should be gone after a replug [unverified].
2. On the host:

   ```
   sudo rm /run/udev/rules.d/60-openrf-bench.rules
   sudo udevadm control --reload
   ```

3. If you have Avatar goggles and used path A, bind the VTX to them again.
4. When finished with the bench work: `toolbox rm -f openrf`, then delete `~/dev/openrf-bench`.
   The window keeps its IDs and settings in `avatar-openrx/window.ini`, probably under
   `~/.config`. Keep it if you want to reconnect without binding again.

## If the toolbox does not work

Upstream publishes `avatar-openrx-x86_64.AppImage` on its GitHub releases page, for processors
with AVX2 [upstream]. It is a prebuilt binary that we have not inspected, and it may not match
commit `83b0b2e`. All the warnings above apply to it.
