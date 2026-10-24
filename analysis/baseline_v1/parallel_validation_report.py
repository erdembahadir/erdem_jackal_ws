#!/usr/bin/env python3
"""Report of parallel_validation.sh: per N wall time, per-instance real-time factor, scans per run, CPU / GPU load, health, agreement with N = 1.
usage: python3 parallel_validation_report.py [N ...] -> parallel_validation.md
Agreement: |difference of the means| <= 2 x pooled repeat std (population std over the 3 repeats) or below the floor (x 1 mm, y 0.3 mm), per scenario and metric."""
import glob
import json
import os
import re
import sys
import time
from collections import defaultdict

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.expanduser('~/erdem_jackal_data/baseline_v1')
Ns = [int(x) for x in sys.argv[1:]] or [1, 2, 3, 4]
METRICS = (('rms_x_mm', 1.0), ('max_x_mm', 1.0), ('rms_y_mm', 0.3), ('max_y_mm', 0.3))


def load(n):
    g = defaultdict(list)
    for f in sorted(glob.glob(os.path.join(here, f'par_n{n}', 'csv', '*.json'))):
        r = json.load(open(f))
        g[r['scenario']].append(r)
    return g


def epoch(line):
    return time.mktime(time.strptime(line[:19], '%Y-%m-%d %H:%M:%S'))


def agree(a, b):
    bad = []
    for sc in a:
        for k, fl in METRICS:
            x, y = np.array([r[k] for r in a[sc]]), np.array([r[k] for r in b.get(sc, [])])
            if not len(y):
                bad.append(f'{sc} missing')
                continue
            if abs(x.mean() - y.mean()) > max(2 * np.sqrt((x.std() ** 2 + y.std() ** 2) / 2), fl):
                bad.append(f'{sc} {k} {x.mean():.2f}->{y.mean():.2f}')
    return bad


base = load(1)
out = ['| N | wall [s] (6 runs) | runs / s speed-up vs N=1 | RTF per instance mean (min) | scans min-max | CPU mean / max [%] | load1 max | GPU util mean / max [%] | GPU mem max [MiB] | discards / restarts | agrees with N=1 |', '|---|---|---|---|---|---|---|---|---|---|---|']
detail = []
wall1 = None
for n in Ns:
    d = os.path.join(here, f'par_n{n}')
    hl = open(os.path.join(d, 'health.log')).read().splitlines()
    wall = float(re.search(r'finished in (\d+) s', '\n'.join(hl)).group(1))
    wall1 = wall1 or wall
    t0, t1 = epoch(hl[0]), epoch([l for l in hl if 'finished in' in l][0])
    g = load(n)
    runs = [r for v in g.values() for r in v]
    per_inst = defaultdict(list)
    for r in runs:
        per_inst[r.get('instance', 'inst0')].append(r['rtf'])
    rtf = '; '.join(f'{k}: {np.mean(v):.2f} ({np.min(v):.2f})' for k, v in sorted(per_inst.items()))
    scans = [r['lidar_msgs'] for r in runs]
    L = np.genfromtxt(os.path.join(data, f'par_n{n}', 'load.csv'), delimiter=',', skip_header=1)
    L = L[(L[:, 0] >= t0) & (L[:, 0] <= t1)]
    cpu, gpu, mem = L[:, 2][~np.isnan(L[:, 2])], L[:, 4][~np.isnan(L[:, 4])], L[:, 5][~np.isnan(L[:, 5])]
    disc = sum('DISCARD' in l for l in hl)
    rest = sum('restart requested' in l and 'sim session' in l for l in hl)
    flagged = sum('health_failed' in r for r in runs)
    bad = agree(base, g) if n != 1 else []
    ok = (len(runs) == 6 and min(scans) >= 238 and max(scans) <= 242 and disc == 0 and flagged == 0 and not bad)
    out.append(f'| {n} | {wall:.0f} | {wall1 / wall:.2f}x | {rtf} | {min(scans)}-{max(scans)} | {cpu.mean():.0f} / {cpu.max():.0f} | {L[:, 3].max():.1f} | {gpu.mean():.0f} / {gpu.max():.0f} | {mem.max():.0f} | {disc} / {rest} | '
               + ('reference' if n == 1 else ('yes' if not bad else 'NO: ' + '; '.join(bad[:4]))) + (' (all checks passed)' if ok else ' (CHECK FAILED)') + ' |')
    detail.append(f'* N={n}: ' + ', '.join(f'{sc} RMS x {np.mean([r["rms_x_mm"] for r in v]):.1f} ± {np.std([r["rms_x_mm"] for r in v]):.1f} / RMS y {np.mean([r["rms_y_mm"] for r in v]):.2f}' for sc, v in sorted(g.items())))
open(os.path.join(here, 'parallel_validation.md'), 'w').write('\n'.join(out) + '\n\n' + '\n'.join(detail) + '\n')
print('\n'.join(out)); print(); print('\n'.join(detail))
