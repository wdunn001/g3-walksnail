# IQ recorder file format (`fpvos-iqp-1`)

Files go to the SD card under `FPVOS/` (`/mnt/media_rw/sdcard0`), where DJI's recorder writes too.

## Stream layout (`.iqp`)

Identical frame framing to OpenOFDM’s IQ recorder (`openofdm-iqp-1`); see OpenOFDM `view/iq_pack.h` and
`docs/TESTING.md` § IQ recorder. Frames are concatenated with no padding between them:

```text
repeat:
  struct iqp_frame_hdr   16 bytes, little-endian
  payload                depends on fmt and n
```

### `struct iqp_frame_hdr`

| Field | Type | Meaning |
|-------|------|---------|
| `magic` | `uint32` | `0x31505149` (`"IQP1"`) |
| `seq` | `uint16` | Frame counter (wraps) |
| `fmt` | `uint8` | Sample format; low 4 bits = format id |
| `shift` | `uint8` | Gain: packed value `v` → int16 `(2v+1) << (shift-1)` when `shift ≥ 1` |
| `n` | `uint16` | Samples in this frame’s payload |
| `peak` | `uint16` | max(\|I\|,\|Q\|) on 16-bit scale (sparse scan) |
| `lost` | `uint32` | Samples missing **before** this frame (ring overrun, RX pause, or queue drop) |

Sample index `k` in the file is at time `k / rate_hz` seconds, **including** lost samples (insert zeros when
expanding to a continuous timeline).

### Payload (`IQ88_22M`)

| `fmt & 0x0f` | Name | Rate | Payload |
|--------------|------|------|---------|
| `13` | `IQ88_22M` | **22.4 MS/s** | `n` × (`int8` I, `int8` Q), 2 bytes per sample |

The reader takes the rate from `fmt`, not from the sidecar: another rate needs a format number of its own.

OpenOFDM’s goggles recorder uses fmt `12` at 30.72 MS/s; `tools/iqrec/iq_read.py` still reads fmt `8`/`9`/`12`
for cross-tool compatibility.

**Bandwidth:** 2 bytes/sample × 22.4e6 ≈ **44.8 MB/s** sustained to the card (~2.7 GB/min).

### Multi-part files

As OpenOFDM: `IQ_0001.iqp`, `IQ_0001_2.iqp`, … each ≤ ~3.9 GiB (FAT32). One stream; `cat` joins in order.

## Sidecar (`.json`)

`IQ_NNNN.json` beside the `.iqp` parts. JSON object, UTF-8.

| Key | Example | Notes |
|-----|---------|-------|
| `format` | `"fpvos-iqp-1"` | This mod’s tag |
| `rate_hz` | `22400000` | Sample rate |
| `sample_format` | `"IQ88_22M"` | From first frame |
| `freq_mhz` | `5839` | LO / channel |
| `nco_500k` | `false` | what the caller says of an NCO of +500 kHz |
| `antenna`, `antenna_name` | `1`, `"ring 1"` | One antenna |
| `gain_mode`, `gain_db_start` | `"auto"`, `12` | |
| `start_utc`, `start_unix_us` | ISO8601, µs | Goggles clock |
| `gain_changes` | `[{sample, frame, gain_db}, …]` | |
| `parts` | `["IQ_0001.iqp", …]` | |
| `complete` | `true` / `false` | Final flush |
| `end` | object | frames, samples, drops, bytes, `why` |

## Host tools

- `tools/iqrec/iq_read.py` — expand to `cs16` / `cs8` / `cf32`, or `--info` summary
- `tools/iqrec/test/iq_rec_test.c` — host test of packer + writer (no hardware)