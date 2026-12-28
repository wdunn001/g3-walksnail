#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The DSP's programs in upstream's simulator as the decoder behind the link (docs/sitl.md). The simulator needs a minute or so for a burst, so this goes in three
steps; which windows the link asks for does not depend on the decoder, so the third run has the same ones as the first.

  sitl_dsp.py run BUILD_DIR VIDEO.h265 DIR [--jobs=4] [sitl_walk's options]     all three; one antenna: format=one8 or one16
  sitl_dsp.py tee DIR CHILD             a decoder for "pipe:": CHILD's answers, and windows and answers into DIR
  sitl_dsp.py replay DIR                a decoder for "pipe:": the answers in DIR/dsp.bin

The C code finds the burst, works out angles and says where each window is, which is the M7's part. Transforms, channel, equaliser, soft values and error correction
are the simulated DSP's (dsp/ceva/avatar_front.py), which also compares each symbol's results with those in C. Bursts in BPSK, which it has no program for, are taken
from CHILD. Blocks are not tried again over 3 symbols."""
import ctypes, json, os, struct, subprocess, sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
BLOCK = 6912
ANSWER = struct.Struct('<IIQ%ds' % BLOCK)


def exactly(f, n):
    b = f.read(n)
    if len(b) != n:
        sys.exit(0)
    return b


def window(f):
    head = exactly(f, 16)
    _, ants, n, _ = struct.unpack('<4I', head)
    return head + exactly(f, 4 * ants * n)


def answer(f):
    n = exactly(f, 4)
    return n + exactly(f, struct.unpack('<I', n)[0] * 4 * ANSWER.size)


def tee(d, child):
    p = subprocess.Popen([child], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    with open(os.path.join(d, 'windows.bin'), 'wb') as w, open(os.path.join(d, 'c.bin'), 'wb') as c:
        while True:
            x = window(sys.stdin.buffer)
            w.write(x), p.stdin.write(x), p.stdin.flush()
            y = answer(p.stdout)
            c.write(y), sys.stdout.buffer.write(y), sys.stdout.buffer.flush()
            w.flush(), c.flush()


def replay(d):
    with open(os.path.join(d, 'dsp.bin'), 'rb') as f:
        while True:
            window(sys.stdin.buffer)
            sys.stdout.buffer.write(answer(f)), sys.stdout.buffer.flush()


class Found(ctypes.Structure):
    _fields_ = [('at', ctypes.c_int), ('metric', ctypes.c_int), ('lag', ctypes.c_uint32), ('power', ctypes.c_uint32)]


C, FRONTS = None, {}


def decode(job):
    """One window: its answer, and what is to be said of it"""
    global C
    number, x, was = job
    sys.path.insert(0, os.path.join(HERE, '..', '..', 'dsp', 'ceva'))
    import avatar_front as af
    bursts, = struct.unpack('<I', was[:4])
    if not bursts:
        return was, None
    blocks = [ANSWER.unpack_from(was, 4 + ANSWER.size * k) for k in range(4 * bursts)]
    words = {b[0] for b in blocks[:4] if b[2]}
    if bursts != 1 or len(words) != 1 or min(words) not in (16, 32, 48):
        return was, dict(window=number, by='c')
    count = words.pop()
    mod = {b: m for m, b in af.BITS.items()}[count // 8]
    if C is None:
        C = af.c_code()
    _, ants, n, _ = struct.unpack('<4I', x[:16])
    assert ants == 1, 'the DSP programs are for one antenna'
    iq, f = ctypes.create_string_buffer(x[16:], 4 * n), Found()
    at = (ctypes.c_void_p * 4)(ctypes.addressof(iq))
    assert C.avatar_find(at, 1, n, 0, n - 8192, ctypes.byref(f)), number
    # the check's buffer holds one burst; the search says where it begins to 64 samples, so a little of what is before it goes in too, and the end's guard is left out
    first = max(0, f.at - 64)
    piece = iq.raw[4 * first:4 * (first + af.BURST)].ljust(4 * af.BURST, b'\0')
    best = (-1, 1)
    for ports in (1, 2):
        ctypes.memmove(C.avatar_test_air(), piece, len(piece))
        if C.avatar_test_open_file(mod, ports, 0, af.SYMBOLS, 1) < 0:
            continue
        C.avatar_test_receive()
        best = max(best, (sum(C.avatar_test_block(b, ctypes.create_string_buffer(BLOCK), ctypes.byref(ctypes.c_int())) for b in range(4)), -ports))
    ports = abs(best[1])
    if (mod, ports) not in FRONTS:
        FRONTS[mod, ports] = af.Front(C, mod, ports == 2)
    front, out, passes = FRONTS[mod, ports], [], []
    before = front.s.pkt

    def done(_):
        got, good = [None] * count, 0
        for p in range(count // 2):
            r = front.pair(p)
            got[p], got[p + count // 2] = r['data']
            good |= (not r['fails'][0]) << p | (not r['fails'][1]) << (p + count // 2)
            passes.append(r['passes'])
        out.append((count, 0, good, af.descrambled(got).ljust(BLOCK, b'\0')))
    front.burst(done=done, there=(0, af.SYMBOLS, True))
    lost = sum(count - bin(b[2]).count('1') for b in out)
    c_lost = sum(count - bin(b[2]).count('1') for b in blocks)
    differ = sum(a[3][144 * w:144 * w + 144] != b[3][144 * w:144 * w + 144] for a, b in zip(out, blocks) for w in range(count) if a[2] >> w & 1 and b[2] >> w & 1)
    return struct.pack('<I', 1) + b''.join(ANSWER.pack(*b) for b in out), dict(window=number, by='dsp', words=4 * count, lost=lost, lost_in_c=c_lost, differ=differ,
                                                                               passes=max(passes), packets=front.s.pkt - before)


def walk(build, video, how, d, options):
    p = subprocess.run([os.path.join(build, 'sitl_walk'), video, '--decoder=pipe:' + how, '--out=' + d] + options, stdout=subprocess.PIPE)
    return json.loads(p.stdout.decode().strip().splitlines()[-1])


def main():
    what, *a = sys.argv[1:]
    if what == 'tee':
        tee(*a)
    elif what == 'replay':
        replay(*a)
    else:
        jobs = next((int(x[7:]) for x in a if x.startswith('--jobs=')), 4)
        build, video, d, *options = [x for x in a if not x.startswith('--')]
        me = "python3 '%s' " % os.path.abspath(__file__)
        for part in ('c', 'dsp'):
            os.makedirs(os.path.join(d, part), exist_ok=True)
        c = walk(build, video, me + "tee '%s' '%s'" % (d, os.path.join(os.path.abspath(build), 'sitl_child')), os.path.join(d, 'c'), options)
        work = []
        with open(os.path.join(d, 'windows.bin'), 'rb') as w, open(os.path.join(d, 'c.bin'), 'rb') as y:
            while w.peek(1) and y.peek(1):
                work.append((len(work), window(w), answer(y)))
        total = {}
        with open(os.path.join(d, 'dsp.bin'), 'wb') as out, ProcessPoolExecutor(jobs) as pool:
            for answer_, said in pool.map(decode, work):
                out.write(answer_)
                if said:
                    print(json.dumps(said), flush=True)
                    total['bursts_' + said['by']] = total.get('bursts_' + said['by'], 0) + 1
                    for k in ('words', 'lost', 'lost_in_c', 'differ'):
                        total[k] = total.get(k, 0) + said.get(k, 0)
        dsp = walk(build, video, me + "replay '%s'" % d, os.path.join(d, 'dsp'), options)
        rx = [open(os.path.join(d, k, 'rx.h265'), 'rb').read() for k in ('c', 'dsp')]
        print('the same video as with the C receiver:', rx[0] == rx[1], '(%d bytes);' % len(rx[1]), 'words that say they are right and are not:', dsp['words_false'])
        print('pictures whole: %d of %d with the DSP, %d with C;' % (dsp['whole'], dsp['made'], c['whole']), json.dumps(total))
        sys.exit(0 if rx[0] == rx[1] and rx[1] and not dsp['words_false'] and not total.get('differ') else 1)


main()
