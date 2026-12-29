#!/usr/bin/env bash
# lane/q-w-fuzz-wiq: walk_file_* / walk_decode_file under ASan/UBSan; walkiq via python3 fuzz. Run from repo root.
if [ -z "${BASH_VERSION:-}" ]; then exec /usr/bin/env bash "$0" "$@"; fi
set -euo pipefail
cd "$(dirname "$0")/.."

AVATAR=(service/avatar_rx.c service/avatar_phy.c service/avatar_fft.c service/avatar_code.c)
SIM=(test/avatar_sim.c service/ar8030_ldpc.c)
WALK=(service/walk_record.c service/walk_feed.c service/walk_link.c service/walk_track.c service/avatar_stream.c service/avatar_receiver.c service/avatar_dsp.c service/avatar_front.c)

cc -std=c11 -g -O1 -no-pie -Wall -Wextra -Werror \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined \
  -Iinclude -Igen -DWALK_RECORD_FUZZ_COUNTERS \
  "${WALK[@]}" "${AVATAR[@]}" "${SIM[@]}" test/walk_record_fuzz.c -o /tmp/walk_record_fuzz -lm -lpthread
timeout 600 /tmp/walk_record_fuzz 800

python3 test/walkiq_fuzz.py
echo "[ok] lane-w-fuzz-wiq.sh finished"