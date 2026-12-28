#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Compares what a candidate decoder reads with a reference, block by block.

  check_decoder.py --candidate 'CMD {iq}' [--snr DB ...] [--cfo HZ] [vector ...]
      against the expected output stored in vectors/
  check_decoder.py --candidate 'CMD {iq}' --reference DECODE_FILE TABLES [--snr DB ...] [--cfo HZ] [vector ...]
      against the reference decoder (decode_file), run now on the same samples; QPSK, 16QAM and 64QAM with one port in use only

The candidate gets a file of 32-bit float I/Q at 22.4 MS/s, whole bursts of 119,296 samples, burst body centred on 0 Hz plus --cfo. It prints one
JSON object per line for each block: {"burst": 0, "block": 0, "ok": true, "seq": 16, "user": "hex", "video": "hex"}.
Other keys are ignored. Blocks it cannot read are left out or have "ok": false.

Result: a block with other content than the reference is WRONG, a block the reference reads and the candidate does not is MISSING,
a block only the candidate reads is EXTRA (against stored output that is WRONG, because every block is listed there).
Exit code 0 only if nothing is wrong and nothing is missing. --allow-missing N accepts N missing blocks, but each vector needs one that is the same.
Control: for each vector the candidate also gets noise in place of the signal. If it reports a block there, it fails: it does not read its input.

What a pass means: the candidate agrees with the stored output, or with the reference decoder. Column "signal" says who made the signal: "own" ones come
from avatar_model.py and prove agreement with PROTOCOL.md only; "reference" ones come from the reference's own generators. None is a recording."""
import argparse, json, os, re, shlex, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = ('seq', 'user', 'video')


def parse(text):
    """JSON lines to {(burst, block): fields}. A bad line or a repeated block is an error of the candidate."""
    out = {}
    for n, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        r = json.loads(line)
        if not r.get('ok'):
            continue
        k = (int(r['burst']), int(r['block']))
        if k in out:
            raise ValueError('line %d: block %s twice' % (n, k))
        out[k] = (int(r['seq']), str(r['user']).lower(), str(r['video']).lower())
    return out


def compare(ref, cand, ref_is_complete):
    wrong = [(k, [f for f, a, b in zip(FIELDS, ref[k], cand[k]) if a != b]) for k in sorted(ref) if k in cand and ref[k] != cand[k]]
    missing = [k for k in sorted(ref) if k not in cand]; extra = [k for k in sorted(cand) if k not in ref]
    if ref_is_complete:
        wrong += [(k, ['not in the reference']) for k in extra]; extra = []
    return wrong, missing, extra


def run_reference(tool, tables, iq, tmp):
    words, out = os.path.join(tmp, 'ref.u64'), os.path.join(tmp, 'ref'); os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    # No added noise: both antennas get the samples the candidate gets.
    subprocess.run([sys.executable, os.path.join(HERE, 'iq_to_words.py'), iq, words, '--snr', '90'], check=True)
    text = subprocess.run([tool, '-j', '2', '-n', '114688', tables, words, out], check=True, capture_output=True, text=True).stdout
    res, last = {}, None
    for line in text.splitlines():
        m = re.match(r'shot (\d+) .* block (\d+) .* seq (-?\d+) len (\d+)$', line)
        if m:
            last = None
            if int(m[3]) >= 0:
                last = (int(m[1]), int(m[2])); f = os.path.join(out, 's%04d_seq%d.bin' % (int(m[1]), int(m[3])))
                if os.path.exists(f):
                    res[last] = (int(m[3]), '', open(f, 'rb').read().hex())
        elif line.startswith('user ') and last in res:
            res[last] = (res[last][0], line.split()[-1], res[last][2])
    return res


def impair(src, dst, snr, cfo, seed):
    import numpy as np
    from avatar_model import BURST, START, load
    x = load(src); rng = np.random.default_rng(seed); p = np.mean(abs(x[x != 0]) ** 2)                 # blanked and unused symbols do not count
    x = x / p ** .5 * np.exp(2j * np.pi * cfo * np.arange(len(x)) / 22.4e6)
    if snr is not None:                                                    # SNR in the occupied 1728 of 2048 carriers
        x = x + rng.normal(size=(len(x), 2)) @ [1, 1j] * (10 ** (-snr / 10) * 2048 / 1728 / 2) ** .5
    x.astype(np.complex64).tofile(dst)


def control(src, dst):
    import numpy as np
    n = os.path.getsize(src) // 8; rng = np.random.default_rng(99)
    (rng.normal(size=(n, 2)) @ [1, 1j] / 2 ** .5).astype(np.complex64).tofile(dst)


def run_candidate(cmd, iq):
    """(blocks, None) or ({}, what went wrong)"""
    r = subprocess.run([w.replace('{iq}', iq) for w in shlex.split(cmd)], capture_output=True, text=True)
    try:
        if r.returncode:
            raise ValueError('exit code %d: %s' % (r.returncode, r.stderr.strip()[-200:]))
        return parse(r.stdout), None
    except (ValueError, KeyError, TypeError) as e:
        return {}, 'candidate output not usable: %s' % e


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--candidate', required=True); p.add_argument('--reference', nargs=2, metavar=('DECODE_FILE', 'TABLES')); p.add_argument('--snr', type=float, nargs='*', default=[])
    p.add_argument('--cfo', type=float, default=0); p.add_argument('--seed', type=int, default=1); p.add_argument('--allow-missing', type=int, default=0)
    p.add_argument('--vectors', default=os.path.join(HERE, 'vectors')); p.add_argument('vector', nargs='*')
    a = p.parse_args(); man = json.load(open(os.path.join(a.vectors, 'manifest.json')))['downlink']; bad = False; count = 0
    if a.vector and set(a.vector) - {v['name'] for v in man}:
        sys.exit('unknown vector: ' + ' '.join(set(a.vector) - {v['name'] for v in man}))
    with tempfile.TemporaryDirectory() as tmp:
        for v in man:
            if (a.vector and v['name'] not in a.vector) or (a.reference and not v['reference_decoder']):
                continue
            for snr in a.snr or [None]:
                iq = os.path.join(tmp, 'x.cf32'); impair(os.path.join(a.vectors, v['file']), iq, snr, a.cfo, a.seed)
                ref = run_reference(*a.reference, iq, tmp) if a.reference else parse(open(os.path.join(a.vectors, v['expected'])).read())
                cand, note = run_candidate(a.candidate, iq); wrong, missing, extra = compare(ref, cand, not a.reference); same = [k for k in ref if cand.get(k) == ref[k]]; count += len(same)
                if not note and snr == (a.snr or [None])[0]:
                    noise = os.path.join(tmp, 'n.cf32'); control(iq, noise); ghost, note = run_candidate(a.candidate, noise)
                    if ghost:
                        note = 'CONTROL: reports %d blocks when given only noise' % len(ghost)
                if not ref and snr is None:
                    note = 'the reference has no block to compare'
                fail = bool(wrong or note or len(missing) > a.allow_missing or (ref and not same)); bad |= fail
                print('%-4s %-18s signal %-9s %-6s reference %d, same %d, wrong %d, missing %d, extra %d %s' % ('FAIL' if fail else 'ok' if ref else 'none', v['name'], 'own' if v['signal_from'].startswith('avatar_model') else 'reference', 'clean' if snr is None else '%g dB' % snr, len(ref), len(same), len(wrong), len(missing), len(extra), note or ''))
                for k, f in wrong:
                    print('       burst %d block %d differs: %s' % (*k, ', '.join(f)))
    if not count:
        print('FAIL no block compared')
    sys.exit(1 if bad or not count else 0)


if __name__ == '__main__':
    main()
