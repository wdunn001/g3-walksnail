#!/usr/bin/env python3
"""The stored signals are clean, so the bits of every word satisfy every check of the code before anything is corrected (docs/avatar/PROTOCOL.md, 8), at every
modulation. A decoder with the odd block row in the wrong place reads them too, but corrects 96 right bits a word.

SPDX-License-Identifier: AGPL-3.0-or-later
"""
import json
import pathlib
import re
import subprocess
import sys
import tempfile

import numpy as np

vectors = pathlib.Path(__file__).resolve().parent.parent / "docs" / "avatar" / "vectors"
bad, seen = [], set()
for v in json.loads((vectors / "manifest.json").read_text())["downlink"]:
    blocks = [json.loads(line) for line in (vectors / v["expected"]).read_text().splitlines()]
    with tempfile.NamedTemporaryFile(suffix=".cf32") as f:
        np.fromfile(vectors / v["file"], np.int8).astype(np.float32).tofile(f.name)
        r = subprocess.run([sys.argv[1], "-clean", f.name], capture_output=True, text=True)
    words, failing, turned = map(int, re.search(r"(\d+) words, (\d+) checks failing before correction, (\d+) bits", r.stderr).groups())
    print(f"{v['name']}: {v['modulation']}, {len(blocks)} blocks, {words} words, {failing} checks failing before correction, {turned} bits corrected")
    seen.add(v["modulation"])
    # 64QAM has 48 words a block, 16QAM 32, QPSK 16, BPSK 8, or 4 sent twice
    each = {"64QAM": [48], "16QAM": [32], "QPSK": [16]}.get(v["modulation"], [4, 8])
    if r.returncode or failing or turned or words not in [n * len(blocks) for n in each]:
        bad.append(v["name"])
if bad or not {"64QAM", "16QAM", "QPSK"} < seen:
    sys.exit("avatar_clean_test: corrected or unread: " + " ".join(bad))
print("avatar_clean_test: ok")
