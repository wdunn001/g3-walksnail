#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The radio's DSP for sitl_walk --dsp=COMMAND: the image in assets/, started by its own loader, in upstream's simulator (dsp/ceva/build_avatar_dsp.py). The AP's
firmware gives it jobs through its mailbox, and a job's time is its packets, as slow as the goggles were measured to be against the simulator.

  sitl_walk VIDEO.h265 --dsp='python3 test/sitl/sitl_dsp.py' dsp=1 bursts=60 ...          20 s and more for each burst that it decodes

What goes back and forth is in sitl_walk.c, chip_job()."""
import ctypes, os, struct, sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'dsp', 'ceva'))
import build_avatar_dsp as b
from avatar_front import M, RATE, c_code


def main():
    there, back = sys.stdin.buffer, os.fdopen(os.dup(1), 'wb')
    os.dup2(2, 1)
    built = b.build(c_code())
    for name, made in (('avatar_dsp_boot.bin', built[0]), ('avatar_dsp.bin', built[1])):
        assert open(os.path.join(ROOT, 'assets', name), 'rb').read() == made, name + ' is not what build_avatar_dsp.py makes'
    chip, a = b.booted(built), built[2]
    tables = ctypes.create_string_buffer(b.TABLES_BYTES)
    assert b.engine_code().avatar_dsp_tables(tables) == 0
    chip.load_bytes(b.TABLES, tables.raw)
    while True:
        head = there.read(16)
        if len(head) < 16:
            return
        op, n, *pieces = struct.unpack('<4I', head)
        for at, v in struct.iter_unpack('<2I', there.read(8 * n)):
            chip.write_u32(at, v)
        for k, size in enumerate(pieces):
            if size:
                chip.load_bytes(chip.read_u32(b.FETCH + 8 * k), there.read(size))
        took = b.run_op(chip, a, op)
        back.write(struct.pack('<d', took * b.CHIP / RATE * 22.4) + chip.dump_bytes(M.out, 32) + chip.dump_bytes(M.fails, 4) + chip.dump_bytes(M.tries, 4))
        if op == b.OP['pair']:
            back.write(chip.dump_bytes(chip.read_u32(b.MB_TO), b.RESULT))
        if op == b.OP['respond']:
            back.write(chip.dump_bytes(M.cir[0], 12288))
        back.flush()


main()
