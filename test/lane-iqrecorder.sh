#!/usr/bin/env bash
# The IQ recorder library and its reader. Run from the repo root (cc, python3 with numpy).
set -euo pipefail
cd "$(dirname "$0")/.."

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cc -std=gnu11 -O1 -Wall -Wextra -Werror -D_GNU_SOURCE -Itools/iqrec tools/iqrec/test/iq_rec_test.c tools/iqrec/sdcard.c \
  -lpthread -o "$out/iq_rec_test"
TMPDIR=$out IQ_REC_KEEP=1 "$out/iq_rec_test"

# what the reader makes of the recorder's own files: the timeline its sidecar tells of
recs=("$out"/iq_rec_*)
python3 - "${recs[0]}/IQ_0001" <<'EOF'
import json, subprocess, sys
base = sys.argv[1]
end = json.load(open(base + ".json"))["end"]
got = json.loads(subprocess.check_output([sys.executable, "tools/iqrec/iq_read.py", base + ".iqp", "--info"]))
assert (got["frames"], got["stream_samples"]) == (end["frames"], end["samples"]), (got, end)
print("iq_read on iq_rec's files: ok")
EOF

python3 test/test_iq_read.py -v
