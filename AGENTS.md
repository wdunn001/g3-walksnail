# AGENTS.md — working in g3-walksnail

## Hard rules

1. **Never write `/system` or `/vendor`** on the goggles. Radio images are loaded into volatile Sparrow2 RAM and
   torn down back to stock O4 firmware on exit or error.
2. **No transmit.** `test/walk_notx_test.py` and `test/walk_l1c_notx_test.c` must pass; do not weaken them.
3. **Never commit proprietary material:** DJI firmware dumps, keys, device serials, decompiled vendor code, vendor
   blobs or calibration files.
4. **Clean room:** do not open the AVATAR-OPENRF source (GPL-2.0-only). Work from the protocol facts.
5. **Keep the `dji_glasses` preload lightweight:** no constructors, no blocking I/O on UI threads, never let spawned
   children inherit `LD_PRELOAD`.
6. **Constants belong in `contract.json`**; commit the regenerated `gen/tg_walksnail_contract.h`.

## Before committing

```sh
sh test/host-tests.sh
cd /path/to/tinkerglass && ./tg dev pack --dir=/path/to/g3-walksnail
```

Agents never flash, install on goggles, run adb against hardware or transmit.

## Commit style

One-line subject `scope: imperative summary`, lowercase scope, no trailing period. No AI co-author trailers.
