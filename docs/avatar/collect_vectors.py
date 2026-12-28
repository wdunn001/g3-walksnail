#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Second half of make_vectors.sh: checks each signal with the reference tools, writes vectors/ and its manifest."""
import hashlib, json, os, re, shutil, subprocess, sys
import numpy as np
from avatar_model import BURST, START, SYM, block_bytes, decode_burst, load, parse_block
from beacon_model import LEN, TRAIN1
from check_decoder import HERE, compare, parse, run_reference



def pick(src, dst):
    """first two bursts in a row full of video, without parameter sets (those of the reference are recorded material)"""
    x = np.memmap(src, np.complex64).reshape(-1, BURST); good = 0
    for i in range(len(x)):
        r = decode_burst(x[i] * np.exp(2j * np.pi * 21875 / 22.4e6 * np.arange(BURST)), 'auto', 8)
        good = good + 1 if all(b['ok'] and b['video'] and '0000000140' not in b['video'] for b in r) else 0
        if good == 2:
            np.asarray(x[i - 1:i + 1]).tofile(dst); return
    sys.exit('no two video bursts in a row')


if sys.argv[1] == 'pick':
    pick(*sys.argv[2:4]); sys.exit()
work, tools, tables = sys.argv[1:4]; V = os.path.join(HERE, 'vectors'); os.makedirs(V, exist_ok=True); down = []
KIND = {'qpsk': 'QPSK', '16qam': '16QAM', '64qam': '64QAM', 'bpsk1': 'BPSK, one copy', 'bpsk2': 'BPSK, two copies', 'ref': 'BPSK, two copies'}


def qam_burst(name):
    """Signal of the reference's block generator (20 MS/s, symbol 14 at sample 3800) put at its place in an empty burst at 22.4 MS/s"""
    x = np.fromfile(name + '.cf32', np.complex64).astype(complex); x = np.r_[np.zeros(4000), x, np.zeros(4000)]; x = np.r_[x, np.zeros(-len(x) % 25)]
    F = np.fft.fft(x); n = len(x); m = n * 28 // 25; G = np.zeros(m, complex); h = n // 2; G[:h] = F[:h]; G[-h:] = F[-h:]; y = np.fft.ifft(G) * m / n
    out = np.zeros(BURST, complex); at = START + 14 * SYM - (4000 + 3800) * 28 // 25; a, b = 14 * SYM + START, 26 * SYM + START; out[a:b] = y[a - at:b - at]      # symbols 14 to 25: block 1
    out.astype(np.complex64).tofile(name + '.burst.cf32'); return parse_block(open(name + '.bin', 'rb').read())


def dump(recs):
    return ''.join(json.dumps({k: r[k] for k in ('burst', 'block', 'ok', 'seq', 'user', 'video')}) + '\n' for r in recs)


for name in 'qpsk_1port qpsk_2port 16qam_1port 16qam_2port 64qam_1port 64qam_2port qpsk_2port_both bpsk1_2port_both bpsk2_2port_both ref_qpsk ref_16qam ref_64qam ref_link ref_link2 ref_bind ref_bind2 ref_video'.split():
    qam = {'ref_qpsk': '2', 'ref_16qam': '4', 'ref_64qam': '6'}.get(name); src = os.path.join(work, name + '.cf32')
    if qam:
        truth = qam_burst(os.path.join(work, 'ref_qam' + qam)); src = os.path.join(work, 'ref_qam%s.burst.cf32' % qam)
    x = load(src); mine = not name.startswith('ref_'); n = len(x) // BURST; assert n * BURST == len(x) and n
    if not mine and not qam:
        x = x * np.exp(2j * np.pi * 21875 / 22.4e6 * np.arange(len(x)))      # burst body to 0 Hz, as in the other files
    for b in range(n):                                                    # header symbols: not valid or recorded material, and no use to a receiver
        x[b * BURST + START:b * BURST + START + 2 * SYM] = 0
    x = x / np.sqrt(np.mean(abs(x[START + 2 * SYM:BURST][x[START + 2 * SYM:BURST] != 0]) ** 2)) * 28; q = np.stack([x.real, x.imag], -1); clipped = int((abs(q) > 127).sum())
    np.clip(np.round(q), -127, 127).astype(np.int8).tofile(os.path.join(V, name + '.cs8')); tmp = os.path.join(work, 'chk.cf32'); y = load(os.path.join(V, name + '.cs8')); y.astype(np.complex64).tofile(tmp)
    video_type = bool(qam) or mine and name[0] != 'b' and not name.endswith('both'); how = ''
    if qam:
        recs = [dict(burst=0, block=1, ok=True, **truth)]
    elif mine:
        sent = open(os.path.join(work, name + '.sent')).read(); recs = [json.loads(l) for l in sent.splitlines()]
    else:
        recs = [dict(burst=b, **r) for b in range(n) for r in decode_burst(y[b * BURST:(b + 1) * BURST], 'auto', 8)]; assert all(r['ok'] for r in recs), name
    if video_type:
        ref = run_reference(os.path.join(tools, 'decode_file'), tables, tmp, work); w, m, e = compare(parse(dump(recs)), ref, True); assert not w and not m, (name, w, m); how = 'reference decode_file reads all %d blocks with exactly this content' % len(ref)
    elif 'bpsk' in name or name in ('ref_link', 'ref_link2', 'ref_bind', 'ref_bind2'):
        u = os.path.join(work, 'chk.u64'); subprocess.run([sys.executable, os.path.join(HERE, 'iq_to_words.py'), tmp, u], check=True)
        t = subprocess.run([os.path.join(tools, 'reply_file'), '-m', '0', '-n', '114688', u], check=True, capture_output=True, text=True).stdout; ids = re.search(r'vtx (\w+) goggles (\w+)', t)
        assert ids, (name, t); want = ids[2] + ids[1]; assert all(want in r['user'] for r in recs), (name, t); how = 'reference reply_file reads VTX %s, goggles %s, the IDs in the expected records' % (ids[1], ids[2])
    elif name == 'ref_video':
        raw = open(os.path.join(work, 'ref_video.rec'), 'rb').read(); assert any(r['video'] for r in recs)
        for r in recs:
            at = raw.find(block_bytes(r['seq'], bytes.fromhex(r['user']), bytes.fromhex(r['video']), 576)); assert at >= 0 and at % 576 == 0, r['seq']
        how = 'all 576 bytes of every block are in the records that stream_test wrote before modulation (DUMPR)'
    else:
        how = 'known input only; the reference has no decoder for video with both ports on'
    open(os.path.join(V, name + '.jsonl'), 'w').write(dump(recs))
    down.append(dict(name=name, file=name + '.cs8', expected=name + '.jsonl', bursts=n, modulation=KIND[name.split('_')[1 if qam else 0]], layout='two ports, both on' if name.endswith('both') else 'two ports, port 1 silent' if name.endswith(('2port', '2')) or qam else 'one port',
                     signal_from='avatar_model.py (rules of PROTOCOL.md)' if mine else 'reference weak_check block generator' if qam else 'reference stream_test', expected_from='encoder input' if mine else 'input of the reference generator' if qam else 'avatar_model.py', confirmed_by=how, reference_decoder=video_type, clipped_values=clipped))
    print(name, n, how, 'clipped', clipped)

b = np.fromfile(os.path.join(work, 'beacons.cf32'), np.complex64).reshape(-1, LEN); b = b / np.sqrt(np.mean(abs(b[:, TRAIN1:]) ** 2)) * 28; b[:, :TRAIN1] = 0      # samples known only as a recording
np.clip(np.round(np.stack([b.real, b.imag], -1)), -127, 127).astype(np.int8).tofile(os.path.join(V, 'beacons.cs8')); shutil.copy(os.path.join(work, 'beacons.txt'), V)
files = sorted(f for f in os.listdir(V) if f.endswith(('.cs8', '.jsonl', '.txt')))
json.dump(dict(format='cs8: signed 8-bit I, Q. downlink 22.4 MS/s, 119296 samples a burst; beacons 5.6 MS/s, 5247 samples each', reference='AVATAR-OPENRF 83b0b2e', downlink=down,
               beacons=dict(file='beacons.cs8', expected='beacons.txt', count=len(b), signal_from='reference beacon_iq', expected_from='message bytes of the reference for the same arguments'),
               sha256={f: hashlib.sha256(open(os.path.join(V, f), 'rb').read()).hexdigest() for f in files}), open(os.path.join(V, 'manifest.json'), 'w'), indent=1)
