#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Numeric model of the Avatar downlink, written from the rules in PROTOCOL.md to test that document.

It is slow and assumes clean, aligned signals. It is not a receiver and is not meant as a base for one.

  avatar_model.py encode OUT.cf32 --bits 1|1x2|2|4|6 --layout 1|2|2both [--seed N] [--records OUT.jsonl] [--ids GOGGLES VTX]
  avatar_model.py decode IN.(cf32|cs8) [--layout auto|1|2]        [--centre HZ]   prints one JSON line per block

Signals are at 22.4 MS/s, 119,296 samples a burst: 4096 samples start signal, 50 symbols."""
import argparse, json, os, re, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'service', 'ar8030_ldpc.c')
START, SYM, CP, N = 4096, 2304, 256, 2048
BURST = START + 50 * SYM
K = np.r_[-864:0, 1:865]


def lfsr(first, lags, n):
    x = list(first)
    while len(x) < n:
        x.append(sum(x[-l] for l in lags) & 1)
    return np.array(x)


P = lfsr([0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0], (2, 3, 10, 11), 2047)          # section 3
A = lfsr([1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0], (9, 11), 2047)
S = lfsr([1] * 15, (14, 15), 32767)                                        # section 9


def c_table(name):
    text = open(SRC).read()
    body = re.search(r'\b%s(?:\[[^\]]*\])+\s*=\s*\{(.*?)\};' % name, text, re.S).group(1)
    return np.array([int(v) for v in re.findall(r'-?\d+', re.sub(r'/\*.*?\*/', '', body, flags=re.S))])


BASE = c_table('k_base').reshape(12, 24)
ORDER = c_table('k_in_third')[(383 + 239 * np.arange(768)) % 768]          # section 7
_c = np.arange(96)
EDGES = [[96 * j + (_c + BASE[i, j]) % 96 for j in range(24) if BASE[i, j] >= 0] for i in range(12)]   # section 8
ODD = np.arange(12) == 5


def pilots(r, two):
    """section 4: carriers with pilots, their values, and the port that owns each"""
    p = r // 2
    m = (K % 9) == ((8 + 3 * p) % 9 if two else (8 + 6 * r) % 9)
    if two and r % 2:
        ph = 1903 + (1364 * (p - 1)) // 3 - (p % 3 == 1)
    else:
        ph = 1903 + (682 * r) // 3
    ph += 231 * (r >= 32)
    val = 2. * P[(ph + np.arange(192)) % 2047] - 1
    odd_is_0 = (p % 3 != 2) ^ (r % 2 == 1)
    port = np.where((K[m] % 2 == 1) == odd_is_0, 0, 1) if two else np.zeros(192, int)
    return m, val, port


def signs(r):
    return 1 - 2. * A[(1758 + r % 32 - K) % 2047]                          # section 5


def places(bits, copies):
    """section 7: (symbol, data carrier, bit in the tone) of each transmitted bit of a block"""
    if copies == 2:
        u = np.arange(9216); n = 2593 * u % 9216
        return n // 768, 767 - n % 768, 0 * u
    u = np.arange(18432 * bits); n = 5185 * (u // bits) % 18432
    return n // 1536, 1535 - n % 1536, bits - 1 - u % bits


def code_index(count):
    i = np.arange(2304)
    one = ORDER[i % 768] + 768 * (i // 768)
    return (2304 * np.arange(count)[:, None] + one).ravel()


def level_table(h):
    """section 6: I and Q level for each h-bit value"""
    g = {1: ['0', '1'], 2: '01 00 10 11'.split(), 3: '011 010 000 001 101 100 110 111'.split()}[h]
    ti, tq = np.zeros(2 ** h), np.zeros(2 ** h)
    for n, b in enumerate(g):
        v = int(b, 2); ti[v] = 2 * n - (2 ** h - 1); tq[v ^ (1 << (h - 1))] = ti[v]
    return ti, tq


SCALE = {1: 1, 2: 2 ** .5, 4: 10 ** .5, 6: 42 ** .5}


def modulate(b):                                                          # b: (..., bits)
    bits = b.shape[-1]
    if bits == 1:
        return 2. * b[..., 0] - 1 + 0j
    h = bits // 2; w = 1 << np.arange(h)[::-1]; ti, tq = level_table(h)
    return (ti[b[..., :h] @ w] + 1j * tq[b[..., h:] @ w]) / SCALE[bits]


def soft(y, var, bits):
    """log likelihood ratios, positive for bit 1 (max-log)"""
    if bits == 1:
        return (4 * y.real / var)[..., None]
    h = bits // 2; ti, tq = level_table(h); out = []
    for v, t in ((y.real, ti), (y.imag, tq)):
        d = -(v[..., None] - t / SCALE[bits]) ** 2 / var[..., None]; idx = np.arange(2 ** h)
        for q in range(h):
            one = (idx >> (h - 1 - q)) & 1 == 1
            out.append(d[..., one].max(-1) - d[..., ~one].max(-1))
    return np.stack(out, -1)


def ldpc_encode(info):                                                    # (words, 1152)
    w = len(info); c = np.concatenate([info, np.zeros((w, 1152), int)], 1); s = np.zeros((w, 12, 96), int)
    for i in range(12):
        s[:, i] = ODD[i]
        for e in EDGES[i]:
            if e[0] < 1152:
                s[:, i] ^= c[:, e]
    # Sum of all block rows leaves the weight-3 parity column with its shift-0 entry; then substitute row by row.
    sh = [BASE[i, 12] for i in range(12) if BASE[i, 12] >= 0]; rows = [i for i in range(12) if BASE[i, 12] >= 0]
    assert sh.count(0) == 1 and len(set(sh)) == 2
    p = np.zeros((w, 12, 96), int); p[:, 0] = s.sum(1) % 2
    for i in range(11):
        t = s[:, i].copy()
        if i in rows:
            t ^= p[:, 0][:, (_c + BASE[i, 12]) % 96]
        if i > 0:
            t ^= p[:, i]
        p[:, i + 1] = t
    c[:, 1152:] = p.reshape(w, 1152)
    assert unsatisfied(c).sum() == 0
    return c


def unsatisfied(c):
    return sum((np.bitwise_xor.reduce(np.stack([c[:, e] for e in EDGES[i]]), 0) != ODD[i]).sum(1) for i in range(12))


def ldpc_decode(llr, iters=40):                                           # positive = 1; (words, 2304)
    L = -llr.copy(); msg = [np.zeros((len(EDGES[i]),) + (len(L), 96)) for i in range(12)]
    for it in range(iters):
        for i in range(12):
            q = np.stack([L[:, e] for e in EDGES[i]]) - msg[i]; a = abs(q); sg = np.where(q < 0, -1., 1.)
            o = np.argsort(a, 0)[:2]; m1 = np.take_along_axis(a, o[:1], 0); m2 = np.take_along_axis(a, o[1:], 0)
            mn = np.where(np.arange(len(q))[:, None, None] == o[:1], m2, m1)
            new = .8 * mn * sg * sg.prod(0) * (-1 if ODD[i] else 1)
            for k, e in enumerate(EDGES[i]):
                L[:, e] = q[k] + new[k]
            msg[i] = new
        hard = (L < 0).astype(int)
        if not unsatisfied(hard).any():
            break
    return hard, unsatisfied(hard)


def descramble(info):
    f = info.ravel(); return np.packbits(f ^ S[(5097 + np.arange(len(f))) % 32767])


def block_bytes(seq, user, video, size):
    n = size // 288; body = (user + video).ljust(280 * n, b'\0'); assert len(body) == 280 * n
    head = bytes([seq & 255]) + len(video).to_bytes(2, 'big') + (32 * len(user)).to_bytes(4, 'big') + b'\x5a'
    return b''.join(head + body[280 * i:280 * i + 280] for i in range(n))


def parse_block(b):
    h = b[:8]; n = len(b) // 288
    if h[7] != 0x5a or any(b[288 * i:288 * i + 8] != h for i in range(n)):
        return None
    vl = h[1] << 8 | h[2]; ul = int.from_bytes(h[3:7], 'big') // 32
    pay = b''.join(b[288 * i + 8:288 * i + 288] for i in range(n))
    if ul + vl > len(pay) or any(pay[ul + vl:]):
        return None
    return {'seq': h[0], 'user': pay[:ul].hex(), 'video': pay[ul:ul + vl].hex()}


def start_signal():
    k = np.r_[-432:0, 1:433]; b = A[1876 - np.arange(864)] ^ (k < 0); b[-1] ^= 1          # section 14
    X = np.zeros(1024, complex); X[k % 1024] = 1 - 2. * b
    x = np.fft.ifft(X); return np.tile(x / np.sqrt(np.mean(abs(x) ** 2)), 4)


def encode_burst(blocks, bits, copies, layout, rng):
    """blocks: four byte strings. Returns (ports, samples)"""
    two = layout != '1'; sym = np.zeros((50, 1536), complex)
    sym[:2] = 2. * np.tile(rng.integers(0, 2, (2, 384)), 4) - 1             # header: not valid, only the shape is right
    for g, b in enumerate(blocks):
        info = np.unpackbits(np.frombuffer(b, np.uint8)).astype(int); info ^= S[(5097 + np.arange(len(info))) % 32767]
        c = ldpc_encode(info.reshape(-1, 1152)); tx = c.ravel()[code_index(len(c))]
        r, d, q = places(bits, copies); cube = np.zeros((12, 1536, bits), int); cube[r, d, q] = tx
        if copies == 2:
            cube[r, d + 768, q] = tx
        sym[2 + 12 * g:14 + 12 * g] = modulate(cube)
    ports = 2 if layout == '2both' else 1; out = np.zeros((ports, BURST), complex)
    for a in range(ports):
        body = []
        for r in range(50):
            X = np.zeros(1728, complex); m, val, own = pilots(r, two); i = np.flatnonzero(m)[own == a]; X[i] = val[own == a]
            if not two:
                v = sym[r]
            else:
                s0, s1 = sym[r & ~1], sym[r | 1]; v = [[s0, -s1.conj()], [s1, s0.conj()]][a][r & 1]      # section 4.4
            X[~m] = v * signs(r)[~m]; F = np.zeros(N, complex); F[K % N] = X; t = np.fft.ifft(F) * N / 1728 ** .5
            body.append(np.r_[t[-CP:], t])
        out[a, START:] = np.concatenate(body)
        if a == 0:
            out[a, :START] = start_signal() * np.exp(2j * np.pi * 21875 * np.arange(START) / 22.4e6)
    return out


def interp(x, y):
    return np.interp(K, x, y.real) + 1j * np.interp(K, x, y.imag)


def decode_burst(x, layout='auto', back=0):
    """x: one burst, start signal included. back: samples of early FFT window"""
    Y = np.stack([np.fft.fft(x[START + SYM * r + CP - back:][:N])[K % N] for r in range(50)]) * np.exp(2j * np.pi * K * back / N)
    if layout == 'auto':
        sc = []
        for two in (False, True):
            v = 0
            for r in range(2, 50):
                if not Y[r].any():                                        # nothing sent in this symbol
                    continue
                m, val, own = pilots(r, two); z = Y[r][m] * val; z = z[own == 0]; v += abs(np.sum(z[1:] * z[:-1].conj())) / np.sum(abs(Y[r][m]) ** 2)
            sc.append(v)
        layout = '2' if sc[1] > sc[0] else '1'
    two = layout == '2'; out = []
    for g in range(4):
        rows = range(2 + 12 * g, 14 + 12 * g); s = np.zeros((12, 1536), complex); pw = np.zeros((12, 1536)); err = []
        if not two:
            for r in rows:
                m, val, _ = pilots(r, False); h = interp(K[m], Y[r][m] * val)[~m]; y = Y[r][~m] * signs(r)[~m]
                s[r - rows[0]] = y * h.conj(); pw[r - rows[0]] = abs(h) ** 2
        else:
            for r in rows[::2]:
                m, _, _ = pilots(r, True); H = []
                for a in (0, 1):
                    q = [(np.flatnonzero(m)[o == a], v[o == a], rr) for rr in (r, r + 1) for _, v, o in [pilots(rr, True)]]
                    i = np.concatenate([w[0] for w in q]); z = np.concatenate([Y[rr][ix] * v for ix, v, rr in q]); o = np.argsort(i); H.append(interp(K[i[o]], z[o])[~m])
                h0, h1 = H; y0, y1 = Y[r][~m] * signs(r)[~m], Y[r + 1][~m] * signs(r + 1)[~m]; i = r - rows[0]
                s[i] = h0.conj() * y0 + h1 * y1.conj(); s[i + 1] = h1.conj() * y0 - h0 * y1.conj(); pw[i] = pw[i + 1] = abs(h0) ** 2 + abs(h1) ** 2
        if not pw.all():
            out.append(dict(block=g, layout=int(layout), bits=0, copies=0, ok=False)); continue
        s /= pw; p2 = np.mean(abs(s) ** 2); s /= p2 ** .5; real = abs(np.mean(s ** 2)) > .7
        tries = [(1, 2), (1, 1)] if real else [(2, 1), (4, 1), (6, 1)]; rec = None; fixed = 0
        for bits, copies in tries:
            L = soft(s, np.full(s.shape, .02), bits); r, d, q = places(bits, copies); v = L[r, d, q]
            if copies == 2:
                v = v + L[r, d + 768, q]
            llr = np.zeros(len(v)); llr[code_index(len(v) // 2304)] = v; hard, bad = ldpc_decode(llr.reshape(-1, 2304), 30); fixed = int((hard.ravel() != (llr > 0)).sum())
            if bad.any():
                continue
            rec = parse_block(descramble(hard[:, :1152]).tobytes())
            if rec:
                break
        out.append(dict(block=g, layout=int(layout), bits=bits, copies=copies, ok=rec is not None, corrected=fixed, **(rec or {})))
    return out


def load(path):
    if path.endswith('.cs8'):
        v = np.fromfile(path, np.int8).astype(float); return v[::2] + 1j * v[1::2]
    return np.fromfile(path, np.complex64).astype(complex)


def main():
    p = argparse.ArgumentParser(); q = p.add_subparsers(dest='cmd', required=True)
    e = q.add_parser('encode'); e.add_argument('out'); e.add_argument('--bits', default='2', choices=['1', '1x2', '2', '4', '6']); e.add_argument('--layout', default='1', choices=['1', '2', '2both']); e.add_argument('--seed', type=int, default=1); e.add_argument('--records'); e.add_argument('--ids', nargs=2)
    d = q.add_parser('decode'); d.add_argument('file'); d.add_argument('--layout', default='auto', choices=['auto', '1', '2']); d.add_argument('--centre', type=float, default=0, help='centre of the burst body in the file, Hz')
    a = p.parse_args()
    if a.cmd == 'encode':
        rng = np.random.default_rng(a.seed); bits, copies = int(a.bits[0]), 2 if a.bits == '1x2' else 1; size = 144 * 8 * bits // copies; cap = size // 288 * 280; blocks, recs = [], []
        for g in range(4):
            user = rng.integers(0, 256, 40, np.uint8).tobytes(); video = rng.integers(0, 256, cap - 40 - 7 * g, np.uint8).tobytes(); seq = (16 * a.seed + g) & 255
            if a.ids:                                                     # the answer of a VTX, section 10.3
                m = bytes([1, g, 2]) + bytes.fromhex(a.ids[0] + a.ids[1]) + bytes(18); f = b'\xff\x5a\x0f' + len(m).to_bytes(2, 'little')
                m = f + bytes([sum(f) & 255]) + m + (sum(m) & 65535).to_bytes(2, 'little'); user = len(m).to_bytes(2, 'little') * 2 + m; video = b''
            blocks.append(block_bytes(seq, user, video, size)); recs.append(dict(burst=0, block=g, ok=True, seq=seq, user=user.hex(), video=video.hex()))
        x = encode_burst(blocks, bits, copies, a.layout, rng)
        if len(x) == 2:                                                   # two transmit antennas over two fixed paths
            x = x[0] + .8 * np.exp(1.1j) * np.roll(x[1], 9)
        np.asarray(x).reshape(-1).astype(np.complex64).tofile(a.out)
        if a.records:
            open(a.records, 'w').writelines(json.dumps(r) + '\n' for r in recs)
    else:
        x = load(a.file); x = x * np.exp(-2j * np.pi * a.centre / 22.4e6 * np.arange(len(x)))
        for b in range(len(x) // BURST):
            for r in decode_burst(x[b * BURST:(b + 1) * BURST], a.layout, 8):
                print(json.dumps(dict(burst=b, **r)))


if __name__ == '__main__':
    main()
