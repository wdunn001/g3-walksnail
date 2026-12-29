#!/usr/bin/env bash
# lane/q-w-fuzz-link: walk_parse / walk_link / walk_feed transfer records under ASan/UBSan. Run from repo root.
if [ -z "${BASH_VERSION:-}" ]; then exec /usr/bin/env bash "$0" "$@"; fi
set -euo pipefail
cd "$(dirname "$0")/.."

AVATAR="service/avatar_rx.c service/avatar_phy.c service/avatar_fft.c service/avatar_code.c service/ar8030_ldpc.c"
WALK="service/walk_link.c service/walk_track.c service/walk_feed.c"

cc -std=c11 -g -O1 -no-pie -Wall -Wextra -Werror \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined \
  -Iinclude -Igen -DWALK_TRANSFER_FUZZ_COUNTERS \
  $WALK $AVATAR test/walk_link_fuzz.c -lm -lpthread -o /tmp/walk_link_fuzz
timeout 600 /tmp/walk_link_fuzz 350
echo "[ok] lane-w-fuzz-link.sh finished"