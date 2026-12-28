# Attribution

The IQ recorder under `tools/iqrec/` is derived from [OpenOFDM](https://github.com/OpenOFDM/openofdm)
(AGPL-3.0-or-later):

| File | OpenOFDM source |
|------|-----------------|
| `iq_pack.h` | `view/iq_pack.h` (frame layout and `iqp_pack_iq88`; MIT header retained in file) |
| `iq_rec.c`, `iq_rec.h` | `view/iq_rec.c`, `view/iq_rec.h` |
| `sdcard.c`, `sdcard.h` | `view/cells_rec.c` (SD card wait helpers only) |
| `iq_read.py` | `tools/iq2cs16.py` (frame parser and unpack; resampler omitted for 22.4 MS/s native) |
| `test/iq_rec_test.c` | `test/iq_rec_test.c` |

Adaptations for tinkerglass-mod-fpvos: sample rate **22.4 MS/s** (`IQP_FMT_IQ88_22M`), sidecar tag
`fpvos-iqp-1`, SD folder `FPVOS/`, no resampler.

## OpenDJI (`iq_pack.h`)

```text
MIT License

Copyright (c) 2026 LAP87

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
