#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-only
# Makes vectors/ again. Only for the person who may handle AVATAR-OPENRF: make_vectors.sh AVATAR_OPENRF_DIR TOOL_DIR WORK_DIR
# TOOL_DIR has decode_file, reply_file, stream_test, beacon_iq and two small wrappers, beacon_msg and qam_dump, see vectors/README.md. Needs numpy and ffmpeg.
set -eu
D=$(cd "$(dirname "$0")" && pwd); REF=$1; T=$2; W=$3; mkdir -p "$W"; cd "$W"; M="python3 $D/avatar_model.py"
for v in "qpsk_1port 2 1 1" "qpsk_2port 2 2 2" "16qam_1port 4 1 3" "16qam_2port 4 2 4" "64qam_1port 6 1 5" "64qam_2port 6 2 6" "qpsk_2port_both 2 2both 7"; do set -- $v
  $M encode $1.cf32 --bits $2 --layout $3 --seed $4 --records $1.sent; done
for v in "bpsk1_2port_both 1 2both 8" "bpsk2_2port_both 1x2 2both 9"; do set -- $v
  $M encode $1.cf32 --bits $2 --layout $3 --seed $4 --ids 1900c3d4 1900a1b2 --records $1.sent; done
for k in link link2 bind bind2; do "$T/stream_test" -iq $k 1 ref_$k.cf32 "$REF/stream/assets" 1900a1b2 1900c3d4 2>/dev/null; done
ffmpeg -v error -y -f lavfi -i testsrc2=size=1280x720:rate=30 -t 4 -pix_fmt yuv420p -f rawvideo v.yuv
DUMPR=ref_video.rec "$T/stream_test" -iq video 60 long.cf32 "$REF/stream/assets" 1900a1b2 1900c3d4 < v.yuv 2>/dev/null
for m in 2 4 6; do "$T/qam_dump" "$REF/app/src/main/assets/tables.bin" $m ref_qam$m; done       # 20 MS/s, block 1 with parts of its neighbours
python3 "$D/collect_vectors.py" pick long.cf32 ref_video.cf32
rm -f beacons.cf32 beacons.txt
python3 -c "
import random; r = random.Random(7)
for i in range(40):
    s = i % 2 == 0; print(r.choice([1, 2, 3, 4]), r.choice([5735, 5770, 5805, 5839]), '%08x' % r.getrandbits(32), '%08x' % r.getrandbits(32), 'search' if s else 'connected', r.randrange(0, 150) if s else r.randrange(160, 2000))" > beacons.list
while read m c g v k n; do "$T/beacon_iq" -m $m -c $c -g $g -v $v $k $n one.cf32 > /dev/null; cat one.cf32 >> beacons.cf32; "$T/beacon_msg" $m $c $g $v $k $n >> beacons.txt; done < beacons.list
python3 "$D/collect_vectors.py" "$W" "$T" "$REF/app/src/main/assets/tables.bin"
