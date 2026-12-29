#!/usr/bin/env bash
# lane/q-w-fuzz-hevc: ASan/UBSan fuzz of avatar_stream.c HEVC cutting and walk_pipeline.c. Run from repo root.
if [ -z "${BASH_VERSION:-}" ]; then exec /usr/bin/env bash "$0" "$@"; fi
set -euo pipefail
cd "$(dirname "$0")/.."

cc -std=c11 -g -O1 -no-pie -Wall -Wextra -Werror \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined \
  -Iinclude -Igen -DHEVC_FUZZ_COUNTERS \
  service/avatar_stream.c service/walk_pipeline.c service/walk_receiver_file.c \
  test/hevc_fuzz.c -o /tmp/hevc_fuzz -lm
timeout 600 /tmp/hevc_fuzz 350

cc -std=c11 -g -O1 -no-pie -Wall -Wextra -Werror \
  -fsanitize=address,undefined -fno-sanitize-recover=undefined \
  -Iinclude -Igen \
  service/avatar_stream.c test/avatar_stream_fuzz.c -o /tmp/avatar_stream_fuzz
timeout 300 /tmp/avatar_stream_fuzz 200

echo "[ok] lane-w-fuzz-hevc.sh finished"