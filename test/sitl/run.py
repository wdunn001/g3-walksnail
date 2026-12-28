#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The scenarios of scenarios.txt through sitl_walk, each in a run of its own, and what ffmpeg says of the video that came out (docs/sitl.md).

run.py BUILD_DIR VIDEO.h265 [--file=scenarios.txt] [--only=NAME,NAME] [--jobs=4] [--seeds=1] [--decoder=...] [--out=DIR] [--table] [--set='NAME=VALUE ...'] [--noffmpeg] [--soak=RUNS]

--soak: runs of 25 s in place of the scenarios, in which something changes at random every half second or so, and all is well again for the last 4 s: by then there
must be video.

What always must hold: no code word that is called right and is not, no NAL unit, no picture and no OSD screen that nobody sent, nothing twice."""
import json, os, random, re, shutil, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
NEVER = ['words_false', 'bad_nals', 'late_nals', 'mixed', 'osd_false']


def scenarios(path):
    for line in open(path):
        line = line.split('#')[0].strip()
        if line:
            name, options, want = [p.strip() for p in line.split('|')]
            yield name, options.split(), want.split()


GOOD = 'snr=25 lose=0 deaf=0 calls=1 echo=0 fade_hz=0 doppler=0 cw=none other=none wifi=none beacon=none dc=0'.split()


def soak(runs):
    """Scenarios nobody thought of"""
    for seed in range(1, runs + 1):
        dice, t, khz, o = random.Random(seed), 1.0, 5805000, ['bursts=3500', 'format=' + random.Random(-seed).choice(['pair8', 'one8', 'quad8', 'one16'])]
        while t < 20.5:
            what = dice.randrange(13)
            if what < 3: v = ['mod=' + dice.choice(['qpsk', '16qam', '64qam', 'bpsk'])]
            elif what == 3: v = ['snr=%.1f' % dice.uniform(-10, 40)]
            elif what == 4: v = ['snr=-30']
            elif what == 5: v = ['lose=%.2f' % dice.choice([0.02, 0.2, 1])]
            elif what == 6: v = ['deaf=%.2f' % dice.choice([0.05, 0.4])]
            elif what == 7: v = dice.choice([['ports=1', 'both=0'], ['ports=2', 'both=1'], ['ports=2', 'both=0']])
            elif what == 8: v = ['echo=%.2f' % dice.uniform(0, 0.8), 'doppler=%d' % dice.randrange(400)]
            elif what == 9: v = [dice.choice(['wifi=5', 'other=-10', 'beacon=20', 'cw=-25', 'dc=3'])]
            elif what == 10: v = ['calls=%d' % dice.randrange(2)]
            elif what == 11:
                khz = dice.choice([5735000, 5770000, 5805000, 5839000])
                o += ['%.3f:rx_khz=%d' % (t + dice.uniform(0, 0.3), khz)]
                v = ['vtx_khz=%d' % khz]
            else: v = GOOD
            o += ['%.3f:%s' % (t, x) for x in v]
            t += dice.expovariate(2) + 0.02
        o += ['21:' + x for x in GOOD + ['mod=' + dice.choice(['qpsk', '16qam', '64qam'])]]
        yield 'soak-%d' % seed, o, ['silence<0.1']


def ffmpeg(path):
    """Pictures it decodes, and complaints: with crccheck it compares each picture with the MD5 that came with it"""
    if '--noffmpeg' in sys.argv: # where there is none; "identical" is proof enough
        return -1, 0
    p = subprocess.run(['ffmpeg', '-hide_banner', '-nostats', '-v', 'error', '-err_detect', 'crccheck', '-i', path, '-map', '0:v', '-f', 'framemd5', '-'], capture_output=True)
    out = p.stdout.decode()
    return sum(1 for l in out.splitlines() if l and l[0] != '#'), len(p.stderr.decode(errors='replace').splitlines())


def run(build, video, name, options, want, decoder, seed, keep):
    d = keep or tempfile.mkdtemp(prefix='sitl-')
    os.makedirs(d, exist_ok=True)
    cmd = [os.path.join(build, 'sitl_walk'), video, '--decoder=' + decoder, '--out=' + d, 'seed=%d' % seed] + options
    try:
        p = subprocess.run(cmd, capture_output=True, timeout=3000)
        lines = p.stdout.decode().strip().splitlines()
        r = json.loads(lines[-1]) if lines else {}
        bad = [] if p.returncode == 0 else ['ended with %d: %s' % (p.returncode, p.stderr.decode()[-200:])]
        if r:
            rx = open(os.path.join(d, 'rx.h265'), 'rb').read()
            r['decoded'], r['complaints'] = ffmpeg(os.path.join(d, 'rx.h265')) if rx else (0, 0)
            r['first'] = r['first_picture'] - r['camera'] if r['first_picture'] >= 0 else 1e9
            due = max(1, (r['seconds'] - max(r['first_picture'], 0)) * r['made'] / max(r['seconds'] - r['camera'], 1e-3))
            r['silence'] = r['seconds'] - r['last_picture'] if r['whole'] else 1e9     # at the end
            r['share'] = min(1.0, r['whole'] / due) if r['whole'] else 0.0
            src = open(video, 'rb').read()
            at = (src * 2).find(rx[:4096]) if rx else -1
            r['identical'] = at >= 0 and rx == (src[at:] + src * (len(rx) // len(src) + 1))[:len(rx)]
            bad += ['%s %d' % (k, r[k]) for k in NEVER if r[k]]
            if r['whole'] and not r['decoded']:
                bad.append('ffmpeg decodes nothing')
            for w in want:
                if w == 'identical':
                    ok = r['identical'] and not r['complaints'] and r['decoded'] in (r['pictures'], -1) and r['share'] > 0.97
                    if not ok: bad.append('not identical (share %.3f, %d complaints)' % (r['share'], r['complaints']))
                    continue
                k, op, v = re.match(r'(\w+)(>=|<=|==|<|>)(.*)', w).groups()
                if not {'>': r[k] > float(v), '<': r[k] < float(v), '==': r[k] == float(v), '>=': r[k] >= float(v), '<=': r[k] <= float(v)}[op]:
                    bad.append('%s is %.4g, not %s%s' % (k, r[k], op, v))
        return name, seed, r, bad
    except subprocess.TimeoutExpired:
        return name, seed, {}, ['took too long']
    finally:
        if not keep: shutil.rmtree(d, ignore_errors=True)


def main():
    a = [x for x in sys.argv[1:] if not x.startswith('--')]
    o = dict((x[2:].split('=', 1) + ['1'])[:2] for x in sys.argv[1:] if x.startswith('--'))
    only = o.get('only', '').split(',') if o.get('only') else None
    more = o.get('set', '').split()
    these = list(soak(int(o['soak']))) if 'soak' in o else scenarios(o.get('file', os.path.join(HERE, 'scenarios.txt')))
    todo = [(n, opt, w, s) for n, opt, w in these if not only or n in only for s in range(1, int(o.get('seeds', 1)) + 1)]
    failed = 0
    if o.get('table'):
        print('| Scenario | Options | Bursts read | Code words lost | Pictures whole | First, s | Longest gap, s | Delay, ms | ffmpeg | |\n|---|---|---|---|---|---|---|---|---|---|')
    with ThreadPoolExecutor(int(o.get('jobs', 4))) as pool:
        jobs = [pool.submit(run, a[0], a[1], n, more + opt, w, o.get('decoder', 'c'), s, os.path.join(o['out'], '%s-%d' % (n, s)) if 'out' in o else None) for n, opt, w, s in todo]
        for (n, opt, w, s), j in zip(todo, jobs):
            name, seed, r, bad = j.result()
            failed += bool(bad)
            if not r:
                print(name, seed, 'FAIL', '; '.join(bad), flush=True)
                continue
            lost = 100 * (1 - r['words_good'] / r['words']) if r['words'] else 0
            f = (r['bursts'], r['on_air'], lost, r['whole'], r['made'], '%.2f' % r['first'] if r['whole'] else '-', r['gap'], r['latency_ms'], r['decoded'], r['complaints'])
            if o.get('table'):
                print('| %s | %s | %d of %d | %.2f %% | %d of %d | %s | %.2f | %.1f | %d, %d | %s |' % ((name, '`' + ' '.join(opt) + '`' if opt else '') + f + ('; '.join(bad),)), flush=True)
            else:
                print('%-22s %d %s bursts %d/%d words lost %.2f%% whole %d/%d first %s gap %.2f delay %.1f ms decoded %d, %d complaints, locks %d searches %d false starts %d%s%s' % (
                    (name, seed, 'FAIL' if bad else 'ok  ') + f + (r['locks'], r['searches'], r['false_starts'], ', DSP %d windows, %d of %d words, flags %x' % (r['dsp_windows'], r['dsp_right'], r['dsp_words'], r['dsp_flags']) if r['dsp_boots'] else '', '\n      ' + '; '.join(bad) if bad else '')), flush=True)
    print('%d runs, %d failed' % (len(todo), failed))
    sys.exit(1 if failed else 0)


main()
