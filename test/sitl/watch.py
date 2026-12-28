#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""A video to look at: what the camera saw beside what the goggles would show, at the same moment, with the OSD (docs/sitl.md).

watch.py BUILD_DIR VIDEO.h265 OUT.mp4 [sitl_walk's options, or the name of a scenario in scenarios.txt]

The right side stands still when no picture comes, and is black before the first. The OSD is drawn in an ordinary font, not in the goggles' own."""
import json, os, subprocess, sys, tempfile

ROWS, COLS, W, H = 20, 53, 1280, 720
HERE = os.path.dirname(os.path.abspath(__file__))


def clock(t):
    return '%d:%02d:%05.2f' % (t // 3600, t // 60 % 60, t % 60)


def screens(path):
    out = []
    for line in open(path):
        if line[0] == '@':
            out.append((float(line[1:]), {}))
        else:
            r, c, v = map(int, line.split())
            out[-1][1].setdefault(r, {})[c] = chr(v) if 32 <= v < 127 else '?'
    return out


def subtitles(path, osd, name, end):
    """Each character in its cell of the OSD's grid, on the right picture"""
    f = open(path, 'w')
    f.write('[Script Info]\nScriptType: v4.00+\nPlayResX: %d\nPlayResY: %d\n\n[V4+ Styles]\nFormat: Name, Fontname, Fontsize, PrimaryColour, OutlineColour, Outline, Shadow, Alignment\n'
            'Style: osd,DejaVu Sans Mono,34,&H00FFFFFF,&H00000000,2,0,5\nStyle: head,DejaVu Sans Mono,26,&H0000FFFF,&H00000000,2,0,8\n\n[Events]\nFormat: Layer, Start, End, Style, Text\n' % (2 * W, H))
    for text, x in (('sent', W // 2), ('received: ' + name, W + W // 2)):
        f.write('Dialogue: 1,%s,%s,head,{\\pos(%d,4)}%s\n' % (clock(0), clock(end), x, text))
    for i, (at, rows) in enumerate(osd):
        to = osd[i + 1][0] if i + 1 < len(osd) else end
        if clock(at) == clock(to):
            continue
        for r, cells in rows.items():
            for c, v in cells.items():
                if v != ' ':
                    f.write('Dialogue: 0,%s,%s,osd,{\\pos(%d,%d)}%s\n' % (clock(at), clock(to), W + (c + .5) * W / COLS, (r + .5) * H / ROWS, v))
    f.close()


def main():
    build, video, out, *options = sys.argv[1:]
    name = ' '.join(options) or 'the usual'
    for line in open(os.path.join(HERE, 'scenarios.txt')):
        p = [x.strip() for x in line.split('#')[0].split('|')]
        if len(options) == 1 and p[0] == options[0]:
            options = p[1].split()
    with tempfile.TemporaryDirectory() as d:
        run = subprocess.run([os.path.join(build, 'sitl_walk'), video, '--out=' + d] + options, stdout=subprocess.PIPE, check=True)
        r = json.loads(run.stdout.decode().strip().splitlines()[-1])
        subtitles(os.path.join(d, 'osd.ass'), screens(os.path.join(d, 'osd.txt')), name, r['seconds'])
        side = '[%d:v]setpts=PTS-0,scale=1280:720[v%d];color=black:s=1280x720:r=60:d=%.3f[b%d];[b%d][v%d]overlay=eof_action=repeat[s%d];'
        graph = ''.join(side % (k, k, r['seconds'], k, k, k, k) for k in (0, 1)) + '[s0][s1]hstack,ass=osd.ass'
        # one side only if nothing came at all
        if not r['pictures']:
            graph = side % (0, 0, r['seconds'], 0, 0, 0, 0) + 'color=black:s=1280x720:r=60:d=%.3f[s1];[s0][s1]hstack,ass=osd.ass' % r['seconds']
        cmd = ['ffmpeg', '-v', 'error', '-y', '-copyts', '-c:v', 'hevc', '-i', 'sent.ivf'] + (['-c:v', 'hevc', '-i', 'rx.ivf'] if r['pictures'] else [])
        subprocess.run(cmd + ['-filter_complex', graph, '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', os.path.abspath(out)], cwd=d, check=True)
    print('%s: %.1f s, %d of %d pictures whole, first after %.2f s, longest gap %.2f s' % (out, r['seconds'], r['whole'], r['made'], r['first_picture'] - r['camera'], r['gap']))


main()
