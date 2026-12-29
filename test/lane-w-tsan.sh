#!/usr/bin/env bash
# lane/q-w-tsan: walk_feed reader thread vs receiver consumer (repo root; cc and python3 with numpy only).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

TG_SDK="${TINKERGLASS:-./tinkerglass}/device/sdk"
if [[ ! -f "${TG_SDK}/tg_contract.h" ]]; then
  echo "lane-w-tsan: missing ${TG_SDK}/tg_contract.h (set TINKERGLASS)" >&2
  exit 1
fi

AVATAR=(service/avatar_rx.c service/avatar_phy.c service/avatar_fft.c service/avatar_code.c)
SIM=(test/avatar_sim.c service/ar8030_ldpc.c)
CORE=(
  service/walk_feed.c service/walk_link.c service/walk_track.c
  service/avatar_stream.c service/avatar_receiver.c service/avatar_dsp.c service/avatar_front.c
)

SRC=(
  -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -I"${TG_SDK}"
  -no-pie -O1 -g
  "${CORE[@]}" "${AVATAR[@]}" "${SIM[@]}"
  test/walk_thread_tsan_test.c
  -lm -lpthread
)

TSAN_BIN=/tmp/walk_thread_tsan_test
if cc "${SRC[@]}" -fsanitize=thread -o "${TSAN_BIN}" 2>/dev/null; then
  "${TSAN_BIN}"
  echo "lane-w-tsan: thread sanitizer run OK"
else
  echo "lane-w-tsan: TSan unavailable, stress loop"
  cc "${SRC[@]}" -o "${TSAN_BIN}"
  export WALK_TSAN_MS=3000
  export WALK_TSAN_STRESS=8
  "${TSAN_BIN}"
fi

python3 -c 'import numpy as np; assert np.zeros(1).shape == (1,)'