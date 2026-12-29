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

CC_BASE=( -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -I"${TG_SDK}" -no-pie -O1 -g )

THREAD_SRC=(
  "${CORE[@]}" "${AVATAR[@]}" "${SIM[@]}"
  test/walk_thread_tsan_test.c
  -lm -lpthread
)

INIT_SRC=(
  service/avatar_phy.c service/avatar_fft.c service/avatar_code.c
  test/walk_avatar_init_tsan_test.c
  -lm -lpthread
)

TSAN_BIN=/tmp/walk_thread_tsan_test
INIT_BIN=/tmp/walk_avatar_init_tsan_test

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

run_init_test() {
  local tsan_flag=()
  if [[ "$1" == tsan ]]; then tsan_flag=( -fsanitize=thread ); fi
  cc "${CC_BASE[@]}" "${tsan_flag[@]}" "${INIT_SRC[@]}" -o "${INIT_BIN}"
  "${INIT_BIN}"
}

run_thread_test() {
  local tsan_flag=()
  if [[ "$1" == tsan ]]; then tsan_flag=( -fsanitize=thread ); fi
  cc "${CC_BASE[@]}" "${tsan_flag[@]}" "${THREAD_SRC[@]}" -o "${TSAN_BIN}"
  "${TSAN_BIN}"
}

if have_tsan; then
  echo "lane-w-tsan: running thread sanitizer build (avatar init concurrent first calls)"
  run_init_test tsan
  echo "lane-w-tsan: avatar init TSan run OK"
  echo "lane-w-tsan: running thread sanitizer build (feed, link, Avatar IQ)"
  run_thread_test tsan
  echo "lane-w-tsan: thread sanitizer run OK"
else
  echo "lane-w-tsan: thread sanitizer unavailable, stress loop"
  run_init_test plain
  echo "lane-w-tsan: avatar init smoke OK"
  cc "${CC_BASE[@]}" "${THREAD_SRC[@]}" -o "${TSAN_BIN}"
  export WALK_TSAN_MS=8000
  export WALK_TSAN_STRESS=8
  echo "lane-w-tsan: running stress binary (${WALK_TSAN_STRESS} rounds x ${WALK_TSAN_MS} ms)"
  "${TSAN_BIN}"
fi