#!/usr/bin/env bash
# lane/q-w-tsan: walk_feed reader thread vs receiver consumer (repo root; cc only).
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
have_tsan() {
  local probe_src=/tmp/walk_tsan_probe_$$.c
  local probe_bin=/tmp/walk_tsan_probe_$$
  cat >"${probe_src}" <<'EOF'
#include "walk_radio_sim.h"

static void probe_air(uint64_t sample, uint32_t n, uint8_t (*out)[8]) {
  (void)sample;
  memset(out, 0, 8u * n);
}
static void probe_host(const uint8_t *data, size_t n) {
  (void)data;
  (void)n;
}

int main(void) {
  sim_init(0, 0, probe_air, probe_host);
  return 0;
}
EOF
  if cc -std=c11 -Wall -Wextra -Werror -Itest -Iinclude -Igen -I"${TG_SDK}" -no-pie -O1 -g -fsanitize=thread "${probe_src}" -o "${probe_bin}" -lm -lpthread >/dev/null 2>&1 &&
      "${probe_bin}" >/dev/null 2>&1; then
    rm -f "${probe_src}" "${probe_bin}"
    return 0
  fi
  rm -f "${probe_src}" "${probe_bin}"
  return 1
}

if have_tsan; then
  cc "${SRC[@]}" -fsanitize=thread -o "${TSAN_BIN}"
  echo "lane-w-tsan: running thread sanitizer build"
  "${TSAN_BIN}"
  echo "lane-w-tsan: thread sanitizer run OK"
else
  echo "lane-w-tsan: thread sanitizer unavailable, stress loop"
  cc "${SRC[@]}" -o "${TSAN_BIN}"
  export WALK_TSAN_MS=15000 # at most: a run ends as soon as all it asks for was seen
  export WALK_TSAN_STRESS=8
  echo "lane-w-tsan: running stress binary"
  "${TSAN_BIN}"
fi
