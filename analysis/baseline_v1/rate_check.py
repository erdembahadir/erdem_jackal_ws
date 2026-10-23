#!/usr/bin/env python3
"""Does the controller rate explain the RMS x change from v1 (wall timers) to v1.1 (node-clock timers)?

v1: 50 Hz wall timer at a real-time factor of about 0.8 = a 20 ms wall period = ~16 ms sim time = ~62.5 Hz sim.  v1.1: 50 Hz sim time.
usage: python3 analysis/baseline_v1/rate_check.py   (after the runs in rate_check/hz50 and rate_check/hz62.5, see rate_check.md) -> rate_check.md
Same tolerance criterion as compare_timing.py: |difference of the means| <= 2 x pooled repeat std (population std, 3 repeats) or below the floor
(RMS/max x 1 mm, RMS/max y 0.3 mm).  Also reports the measured controller period (median of the dbg time stamps) per set.
"""
import glob
import json
import os

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.expanduser('~/erdem_jackal_data/baseline_v1')
SCEN = ['steady_belt0.8_inc0', 'step_0.3_to_0.8']
METRICS = (('rms_x_mm', 1.0), ('max_x_mm', 1.0), ('rms_y_mm', 0.3), ('max_y_mm', 0.3))


def load(d, s):
    return [json.load(open(f)) for f in sorted(glob.glob(os.path.join(here, d, 'csv', f'{s}_pid_estimate_r*.json')))]


def period_ms(sub, s):
    p = []
    for f in sorted(glob.glob(os.path.join(data, sub, 'csv', f'{s}_pid_estimate_r?_dbg.csv'))):
        t = np.loadtxt(f, delimiter=',', skiprows=1, usecols=0)
        p.append(np.median(np.diff(t)) * 1e3)
    return np.mean(p) if p else float('nan')


def cmp(a, b):
    cells, ok = [], True
    for k, floor in METRICS:
        x, y = np.array([r[k] for r in a]), np.array([r[k] for r in b])
        pooled = np.sqrt((x.std() ** 2 + y.std() ** 2) / 2)
        good = abs(x.mean() - y.mean()) <= max(2 * pooled, floor)
        ok &= good
        cells.append(f'{x.mean():.1f} ± {x.std():.1f} → {y.mean():.1f} ± {y.std():.1f}' + ('' if good else ' ✗'))
    return cells, ok


sets = {'50 Hz (rate_check)': ('rate_check/hz50', 'rate_check/hz50'), '62.5 Hz (rate_check)': ('rate_check/hz62.5', 'rate_check/hz62.5'),
        'v1.1 matrix 50 Hz': ('timing_fix', 'timing_fix'), 'v1 (wall timer)': ('matrix', 'matrix')}
out = ['| scenario | set | n | RMS x [mm] | max x [mm] | RMS y [mm] | max y [mm] | controller period [ms] |', '|---|---|---|---|---|---|---|---|']
for s in SCEN:
    for name, (d, sub) in sets.items():
        rs = load(d, s)
        if not rs:
            continue
        f = lambda k: f'{np.mean([r[k] for r in rs]):.1f} ± {np.std([r[k] for r in rs]):.1f}'
        out.append(f'| {s} | {name} | {len(rs)} | {f("rms_x_mm")} | {f("max_x_mm")} | {f("rms_y_mm")} | {f("max_y_mm")} | '
                   f'{period_ms(sub if sub != "matrix" else "matrix", s):.2f} |')
out += ['', '| scenario | comparison | RMS x | max x | RMS y | max y | within spread |', '|---|---|---|---|---|---|---|']
for s in SCEN:
    for lab, A, B in (('50 Hz → 62.5 Hz (same session)', 'rate_check/hz50', 'rate_check/hz62.5'),
                      ('v1.1 matrix 50 Hz → 62.5 Hz', 'timing_fix', 'rate_check/hz62.5'),
                      ('v1 → 62.5 Hz (does the rate reproduce v1?)', 'matrix', 'rate_check/hz62.5'),
                      ('v1 → v1.1 matrix 50 Hz (the change to explain)', 'matrix', 'timing_fix')):
        a, b = load(A, s), load(B, s)
        if a and b:
            c, ok = cmp(a, b)
            out.append(f'| {s} | {lab} | ' + ' | '.join(c) + f' | {"yes" if ok else "NO"} |')
open(os.path.join(here, 'rate_check.md'), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
