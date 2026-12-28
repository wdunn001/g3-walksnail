#!/usr/bin/env python3
"""The stored signals are clean, so their bits satisfy every check of the code before anything is corrected (docs/avatar/PROTOCOL.md, 8).
ref_64qam has an echo and only one block to measure the channel by: a few points fall over their borders, under 8 bits a word.
A decoder with the odd block row in the wrong place reads them too, but corrects 96 right bits a word.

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
bad = []
for v in json.loads((vectors / "manifest.json").read_text())["downlink"]:
    with tempfile.NamedTemporaryFile(suffix=".cf32") as f:
        np.fromfile(vectors / v["file"], np.int8).astype(np.float32).tofile(f.name)
        r = subprocess.run([sys.argv[1], "-clean", f.name], capture_output=True, text=True)
    print(v["name"] + r.stderr.strip()[r.stderr.strip().rfind(":"):])
    words, turned = (int(w) for w in re.search(r"(\d+) words, (\d+) bits", r.stderr).groups())
    if not words or turned > (8 * words if v["name"] == "ref_64qam" else 0):
        bad.append(v["name"])
if bad:
    sys.exit("avatar_clean_test: corrected or unread: " + " ".join(bad))
print("avatar_clean_test: ok")
