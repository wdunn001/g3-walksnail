#!/usr/bin/env bash
# lane/q-w-tsan: threads under ThreadSanitizer: first use of the receiver's tables, and walk_feed's reader against the receiver. Run from repo root (cc only).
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
FEED=(
  service/walk_feed.c service/walk_link.c service/walk_track.c
  service/avatar_stream.c service/avatar_receiver.c service/avatar_dsp.c service/avatar_front.c
)

FLAGS=(-std=c11 -Wall -Wextra -Werror -Iinclude -Igen -I"${TG_SDK}" -no-pie -O1 -g)
INIT=(service/avatar_phy.c service/avatar_fft.c service/avatar_code.c test/avatar_init_race_test.c -lm -lpthread)
THREAD=("${FEED[@]}" "${AVATAR[@]}" "${SIM[@]}" test/walk_thread_tsan_test.c -lm -lpthread)

OUT=$(mktemp -d)
trap 'rm -rf "${OUT}"' EXIT

# Can this machine build and run a program with threads under the sanitizer? If not, why. The sanitizer cannot live with some kernels' address
# randomization ("unexpected memory mapping"): then without it, where setarch may. Sets RUN, what to put before such a program.
RUN=()
have_tsan() {
  cat >"${OUT}/probe.c" <<'EOF'
#include <pthread.h>
static void *thread(void *arg) { return arg; }
int main(void) {
    pthread_t t;
    return pthread_create(&t, 0, thread, 0) || pthread_join(t, 0);
}
EOF
  if ! cc -fsanitize=thread -no-pie "${OUT}/probe.c" -o "${OUT}/probe" -lpthread >"${OUT}/log" 2>&1; then return 1; fi
  local how _
  for how in "" "setarch -R"; do
    read -r -a RUN <<<"${how}"
    # some layouts fit and some do not: one good run says little
    for _ in 1 2 3 4 5 6 7 8 9 10; do timeout 20 "${RUN[@]}" "${OUT}/probe" >"${OUT}/log" 2>&1 || continue 2; done
    return 0
  done
  return 1
}

if have_tsan; then
  echo "lane-w-tsan: with thread sanitizer"
  cc "${FLAGS[@]}" -fsanitize=thread "${INIT[@]}" -o "${OUT}/init"
  timeout 300 "${RUN[@]}" "${OUT}/init"
  cc "${FLAGS[@]}" -fsanitize=thread "${THREAD[@]}" -o "${OUT}/threads"
  # at most: a run ends as soon as all it asks for was seen
  WALK_TSAN_MS=240000 timeout 300 "${RUN[@]}" "${OUT}/threads"
  echo "lane-w-tsan: thread sanitizer run OK"
else
  echo "lane-w-tsan: NO thread sanitizer here, only stress:"
  head -5 "${OUT}/log"
  cc "${FLAGS[@]}" "${INIT[@]}" -o "${OUT}/init"
  timeout 300 "${OUT}/init"
  cc "${FLAGS[@]}" "${THREAD[@]}" -o "${OUT}/threads"
  WALK_TSAN_MS=15000 WALK_TSAN_STRESS=8 timeout 300 "${OUT}/threads"
  echo "lane-w-tsan: stress run OK"
fi
