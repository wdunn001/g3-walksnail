#!/usr/bin/env bash
# lane/q-w-fuzz-rx: ASan/UBSan fuzz of walk_receiver_radio() / service/avatar_receiver.c. Run from repo root (cc only).
if [ -z "${BASH_VERSION:-}" ]; then exec /usr/bin/env bash "$0" "$@"; fi
set -euo pipefail
cd "$(dirname "$0")/.."

AVATAR=(service/avatar_rx.c service/avatar_phy.c service/avatar_fft.c service/avatar_code.c)
SIM=(test/avatar_sim.c service/ar8030_ldpc.c)
RX=(service/avatar_stream.c service/avatar_receiver.c service/avatar_dsp.c service/avatar_front.c)

cc -std=c11 -g -O1 -no-pie -Wall -Wextra -Werror \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined \
  -Iinclude -Igen -DAVATAR_RECEIVER_FUZZ_COUNTERS \
  "${AVATAR[@]}" "${SIM[@]}" "${RX[@]}" test/avatar_receiver_fuzz.c -o /tmp/avatar_receiver_fuzz -lm
timeout 900 /tmp/avatar_receiver_fuzz 1200