#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Numeric model of the Avatar uplink beacon (PROTOCOL.md section 11), and the derivation of its bit order from recordings.

  beacon_model.py derive ORDER.json MESSAGES.txt BEACONS.(cf32|cs8)    order from beacons whose 36 message bytes are known
  beacon_model.py decode ORDER.json BEACONS.(cf32|cs8)                 prints the message bytes of each beacon, in hex

A beacon is 5247 samples at 5.6 MS/s. MESSAGES.txt has 72 hex digits per line, one line per beacon."""
import json, sys
import numpy as np
from avatar_model import A, BASE, S, ODD

LEN, K = 5247, np.r_[-216:0, 1:217]
TRAIN1, TRAIN2, DATA = 767, 1279, 1791                        # section 11.1, sample numbers in the beacon; DATA: prefix of the first data symbol
Z = 24
SH = np.where(BASE < 0, -1, BASE * Z // 96)
_c = np.arange(Z)
EDGES = [[Z * j + (_c + SH[i, j]) % Z for j in range(24) if SH[i, j] >= 0] for i in range(12)]


def encode(info):
    """rate 1/2, n = 576, parity bits as sent: checks of block row 5 are odd"""
    H = np.zeros((288, 576), np.uint8)
    for i in range(12):
        for e in EDGES[i]:
            H[Z * i + _c, e] ^= 1
    M = np.c_[H[:, 288:], (H[:, :288] @ info.T + np.repeat(ODD, Z)[:, None]) % 2].astype(np.uint8)
    for c in range(288):
        q = c + np.flatnonzero(M[c:, c])[0]; M[[c, q]] = M[[q, c]]; e = np.flatnonzero(M[:, c]); M[e[e != c]] ^= M[c]
    return np.concatenate([info, M[:, 288:].T], 1)


def data_mask(d):
    return K % 9 != (6, 3, 0)[d % 3]


def signs(d):
    return 1 - 2. * (A[(1108 + d - K) % 2047] ^ (d & 1))


def training():
    b = 1 ^ A[1443 - np.arange(432)]; b[[215, 431]] ^= 1; return 1 - 2. * b


def demod(x):
    """2304 soft values of the data places, positive for bit 0, channel removed with the training symbol"""
    f = [np.fft.fft(x[at:at + 512])[K % 512] for at in [TRAIN2] + [DATA + 576 * d + 64 for d in range(6)]]; h = f[0] * training(); out, fixed = [], []
    for d in range(6):
        y = (f[1 + d] / h * (-1j) ** (d + 1)).real * signs(d); out.append(y[data_mask(d)]); fixed.append(y[~data_mask(d)])
    return np.concatenate(out), np.concatenate(fixed)


def load(path):
    if path.endswith('.cs8'):
        v = np.fromfile(path, np.int8).astype(float); x = v[::2] + 1j * v[1::2]
    else:
        x = np.fromfile(path, np.complex64).astype(complex)
    return x.reshape(-1, LEN)


def white(b):
    return b ^ S[(5097 + np.arange(288)) % 32767]


def derive(msgs, beacons):
    info = np.stack([white(np.unpackbits(np.frombuffer(bytes.fromhex(m), np.uint8)).astype(int)) for m in msgs]); c = encode(info)
    rx = np.stack([(demod(x)[0] < 0).astype(int) for x in beacons]); keys = {}
    for i in range(576):
        keys.setdefault(tuple(c[:, i]), []).append(i)
    order = [keys.get(tuple(rx[:, p]), []) for p in range(2304)]
    for p in range(1152):                                                 # place p + 1152 carries code bit + 288: parity bits always vary
        both = [v for v in order[p] if v + 288 in order[p + 1152]]; order[p], order[p + 1152] = both, [v + 288 for v in both]
    return order


def main():
    if sys.argv[1] == 'derive':
        o = derive(open(sys.argv[3]).read().split(), load(sys.argv[4])); n = np.array([len(v) for v in o])
        print('places with one candidate %d, several %d, none %d' % ((n == 1).sum(), (n > 1).sum(), (n == 0).sum()))
        json.dump(o, open(sys.argv[2], 'w'))
        sys.exit(0 if (n == 1).all() else 1)
    o = np.array([v[0] for v in json.load(open(sys.argv[2]))])
    for x in load(sys.argv[3]):
        y, f = demod(x); s = np.zeros(576); np.add.at(s, o, y); b = (s[:288] < 0).astype(int); full = encode(b[None])[0]
        print(np.packbits(white(b)).tobytes().hex(), 'parity errors', int((full != (s < 0)).sum()), 'fixed carriers wrong', int((f < 0).sum()))


if __name__ == '__main__':
    main()
