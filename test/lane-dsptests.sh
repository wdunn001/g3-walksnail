#!/bin/bash
# Run from repo root on the g3-build host (needs python3).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"


echo "== ceva_asm built-in selftest =="
python3 dsp/ceva/sdk/ceva_asm.py selftest

echo "== ceva_sim built-in selftest =="
python3 dsp/ceva/sdk/ceva_sim.py selftest

echo "== lane DSP toolchain tests =="
python3 test/dsp_toolchain_test.py

echo "[ok] lane-dsptests.sh finished"