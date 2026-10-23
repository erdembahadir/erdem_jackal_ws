#!/usr/bin/env python3
"""Stage 3c part 4: PID on the estimate, Stage 3 vs Stage 3b vs Stage 3c (dt=0 fix).  usage: python3 analysis/stage3c/compare_pid.py
Writes fixed/comparison_pid.md.  Cells: mean +- std over 3 repeats."""
import csv
import glob
import json
import os
from collections import defaultdict

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
an = os.path.dirname(here)
s3 = [r for r in csv.DictReader(open(os.path.join(an, 'stage3', 'runs.csv'))) if r['source'] == 'estimate' and r['controller'] == 'pid']
s3b = [r for r in csv.DictReader(open(os.path.join(an, 'stage3b', 'runs.csv'))) if r['source'] == 'estimate' and r['controller'] == 'pid']
s3c = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(here, 'fixed', 'E', 'csv', '*.json')))]


def grp(rows):
    g = defaultdict(list)
    for r in rows:
        g[r['scenario']].append(r)
    return g


def ms(rs, k, fmt='{:.1f}'):
    a = np.array([float(r[k]) for r in rs if r.get(k) not in (None, '') and float(r[k]) == float(r[k])])
    return (fmt + ' ± ' + fmt).format(a.mean(), a.std()) if len(a) else '-'


def cnt(rs, k):
    return sum(int(float(r.get(k, 0) or 0)) for r in rs)


g3, g3b, g3c = grp(s3), grp(s3b), grp(s3c)
out = ['| scenario | RMS x Stage 3 | RMS x Stage 3b | RMS x Stage 3c | max x 3 / 3b / 3c [mm] | RMS y 3 / 3b / 3c [mm] | estops 3 / 3b / 3c | holds 3b / 3c | re-entry active 3c [%] |',
       '|---|---|---|---|---|---|---|---|---|']
order = [s for s in dict.fromkeys(r['scenario'] for r in s3)]
for s in order:
    a, b, c = g3[s], g3b.get(s, []), g3c.get(s, [])
    re_ = np.mean([100 * float(r.get('reentry_frac', np.nan)) for r in c]) if c else float('nan')
    out.append(f'| {s} | {ms(a, "rms_x_mm")} | {ms(b, "rms_x_mm")} | {ms(c, "rms_x_mm")} | '
               f'{ms(a, "max_x_mm", "{:.0f}")} / {ms(b, "max_x_mm", "{:.0f}")} / {ms(c, "max_x_mm", "{:.0f}")} | '
               f'{ms(a, "rms_y_mm")} / {ms(b, "rms_y_mm")} / {ms(c, "rms_y_mm")} | '
               f'{cnt(a, "estop_events")} / {cnt(b, "estop_events")} / {cnt(c, "estop_events")} | '
               f'{cnt(b, "hold_events")} / {cnt(c, "hold_events")} | {re_:.1f} |')
open(os.path.join(here, 'fixed', 'comparison_pid.md'), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
