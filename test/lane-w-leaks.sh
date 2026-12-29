#!/usr/bin/env bash
# lane/q-w-leaks — service error-path resource leak tests (run from repo root).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

TG_SDK="${TINKERGLASS:-./tinkerglass}/device/sdk"
if [[ ! -f "${TG_SDK}/tg_contract.h" ]]; then
    echo "lane-w-leaks: missing ${TG_SDK}/tg_contract.h (set TINKERGLASS)" >&2
    exit 1
fi

cc -std=c11 -Wall -Wextra -Werror -rdynamic -Iinclude -Igen -I"${TG_SDK}" \
  service/fpvos_enlarge.c test/fpvos_enlarge_test.c -ldl -lm -lpthread -o /tmp/fpvos_enlarge_test
timeout 120 /tmp/fpvos_enlarge_test

cc -std=c11 -Wall -Wextra -Werror -rdynamic -Iinclude -Igen -I"${TG_SDK}" \
  -Wl,--wrap=socket -Wl,--wrap=pthread_mutex_destroy \
  service/fpvos_osd_link.c service/fpvos_enlarge.c service/fpvos_session.c service/s2_loader.c \
  test/service_leak_test.c -ldl -lm -lpthread -o /tmp/service_leak_test
timeout 120 /tmp/service_leak_test

cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -Ipreload -I"${TG_SDK}" \
  test/video_close_test.c service/fpvos_enlarge.c service/panel_out.c service/fpvos_osd_link.c \
  -ldl -lm -lpthread -o /tmp/video_close_test
timeout 60 /tmp/video_close_test

cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -Ipreload -I"${TG_SDK}" \
  test/video_ion_leak_test.c service/fpvos_enlarge.c service/panel_out.c service/fpvos_osd_link.c \
  -ldl -lm -lpthread -o /tmp/video_ion_leak_test
timeout 120 /tmp/video_ion_leak_test
