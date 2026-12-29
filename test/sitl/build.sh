#!/bin/sh
# build.sh OUT_DIR: the software-in-the-loop programs (docs/sitl.md). From the repository's directory; needs cc only.
# SPDX-License-Identifier: AGPL-3.0-or-later
set -e
OUT=$1
CC="cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -Ipreload -Itinkerglass/device/sdk -no-pie"
mkdir -p "$OUT/o"
RX="avatar_rx avatar_phy avatar_fft avatar_code"
for f in $RX avatar_stream avatar_receiver avatar_dsp avatar_front ar8030_ldpc walk_link walk_track walk_pipeline; do $CC -O2 -c service/$f.c -o "$OUT/o/$f.o" & done
$CC -O2 -c test/avatar_sim.c -o "$OUT/o/avatar_sim.o" &
$CC -O3 -ffast-math -c test/sitl/sitl_air.c -o "$OUT/o/sitl_air.o" &
for f in sitl_cfg sitl_vtx sitl_stage sitl_child sitl_wave sitl_walk; do $CC -O2 -c test/sitl/$f.c -o "$OUT/o/$f.o" & done
$CC -O1 -Wno-unused-function -c test/sitl/sitl_l1c.c -o "$OUT/o/sitl_l1c.o" &
wait
o() { for f in "$@"; do printf '%s ' "$OUT/o/$f.o"; done; }
$CC -Wl,--wrap=avatar_stream_burst $(o $RX avatar_stream avatar_receiver avatar_dsp avatar_front ar8030_ldpc walk_link walk_track walk_pipeline avatar_sim sitl_air sitl_cfg sitl_vtx sitl_stage sitl_walk sitl_l1c) -o "$OUT/sitl_walk" -lm
$CC $(o $RX sitl_child) -o "$OUT/sitl_child" -lm
$CC $(o avatar_sim avatar_phy avatar_code ar8030_ldpc avatar_rx avatar_fft sitl_cfg sitl_vtx sitl_wave) -o "$OUT/sitl_wave" -lm
