#!/usr/bin/env python3
"""No path transmits: what mod.json builds, with everything it includes, has nothing to transmit with.

A check on the source. walk_l1c_notx_test.c runs the radio program itself, walk_bridge_test.c the command list.

SPDX-License-Identifier: AGPL-3.0-or-later
"""
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
mod = json.loads((ROOT / "mod.json").read_text())

units = list(mod["build"]["preload"]["src"])
for b in mod["build"]["bins"].values():
    units += b["src"]
units += [i["src"] for i in mod["build"]["images"].values()]

seen, todo = set(), [ROOT / u for u in units]
while todo:
    f = todo.pop().resolve()
    if f in seen:
        continue
    seen.add(f)
    for inc in re.findall(r'^\s*#\s*include\s+"([^"]+)"', f.read_text(), re.M):
        for d in (f.parent, ROOT / "include", ROOT, ROOT / "gen", ROOT / "preload"):
            if (d / inc).is_file():
                todo.append(d / inc)
                break  # the rest are the SDK's


def code(f):
    """Without comments."""
    return re.sub(r"/\*.*?\*/|//[^\n]*", " ", f.read_text(), flags=re.S)


# names of the things that transmit, and the registers of the TXDFE (0x52087000, 0x52089f00) and the TX DAC (0x48059600)
BANNED = re.compile(
    r"txdfe|tx_stage|stream_duplex|sched_start|fpvos_sched|rfc_splice|tx_pwr|tx_cal|tx_loopback|loopback_enter|"
    r"tx_bank_seq|ar8030|open8030|live[-_]tx|0x52087[0-9a-f]{3}|0x52089f[0-9a-f]{2}|0x480596[0-9a-f]{2}|AFE_BASE\s*\+\s*0x(16[0-9a-f]{2}|00a[0-9a-f])|"
    r"\bwrite_shm\b|CMD_WRITE_SHM|CMD_WRSHM|CMD_TX_", re.I)

bad = []
for f in sorted(seen):
    for n, line in enumerate(code(f).split("\n"), 1):
        m = BANNED.search(line)
        if m:
            bad.append(f"{f.relative_to(ROOT)}:{n}: {m.group(0)}")

# both ends of the bridge go by the one command list
for unit in ("service/s2_loader.c", mod["build"]["images"]["walksnail_ap.bin"]["src"]):
    if "walk_cmd_allowed(" not in code(ROOT / unit):
        bad.append(f"{unit}: does not check the command list")

# the AP asks the radio program for tuning only
ap = code(ROOT / mod["build"]["images"]["walksnail_ap.bin"]["src"])
ops = set(re.findall(r"FPVOS_L1C_CMD_\w+", ap))
if ops != {"FPVOS_L1C_CMD_TUNE"}:
    bad.append(f"AP posts {sorted(ops)}")

for p in mod["capabilities"]:
    if re.search(r"\btransmits?\b", p) and not re.search(r"\b(never|not|no)\b", p):
        bad.append(f"capability: {p}")

if bad:
    print("\n".join(bad))
    sys.exit(f"walk_notx_test: {len(bad)} finding(s) in {len(seen)} files")
print(f"walk_notx_test: OK ({len(seen)} files)")
