#!/usr/bin/env python3
"""Stage 3c part 3/4: tables from analysis/stage3c/<root>/<variant>/csv/*.json.

usage: python3 analysis/stage3c/ablation_report.py [ROOT=ablation]    -> ROOT/ablation_table.md, ROOT/runs.csv
Cells are mean +- std over the repeats.  Hold counts are totals per cause over the repeats (runs in brackets).
"""
import csv
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.join(here, sys.argv[1] if len(sys.argv) > 1 else 'ablation')
rows = []
for f in sorted(glob.glob(os.path.join(root, '*', 'csv', '*.json'))):
    r = json.load(open(f))
    r['variant'] = f.split(os.sep)[-3]
    rows.append(r)
keys = sorted({k for r in rows for k in r})
with open(os.path.join(root, 'runs.csv'), 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=keys)
    w.writeheader()
    w.writerows(rows)
g = defaultdict(list)
for r in rows:
    g[(r['scenario'], r['variant'])].append(r)
scen = list(dict.fromkeys(r['scenario'] for r in rows))
var = sorted({r['variant'] for r in rows})


def ms(rs, k, fmt='{:.1f}'):
    a = np.array([r[k] for r in rs if k in r and r[k] == r[k]], dtype=float)
    return (fmt + ' ± ' + fmt).format(a.mean(), a.std()) if len(a) else '-'


out = ['| scenario | var | n | RMS x [mm] | max x [mm] | RMS y [mm] | max y [mm] | holds (lidar_outage / watchdog) | estops | re-entry active [%] | jump detections / run |',
       '|---|---|---|---|---|---|---|---|---|---|---|']
for s in scen:
    for v in var:
        rs = g.get((s, v), [])
        if not rs:
            continue
        hl = sum(r.get('hold_lidar_outage', 0) for r in rs)
        hw = sum(r.get('hold_watchdog', 0) for r in rs)
        hr = sum(1 for r in rs if r.get('hold_events', 0))
        es = sum(r.get('estop_events', 0) for r in rs)
        re_ = np.mean([100 * r.get('reentry_frac', np.nan) for r in rs])
        jp = np.mean([r.get('jump_events', np.nan) for r in rs])
        out.append(f'| {s} | {v} | {len(rs)} | {ms(rs, "rms_x_mm")} | {ms(rs, "max_x_mm")} | {ms(rs, "rms_y_mm", "{:.2f}")} | '
                   f'{ms(rs, "max_y_mm", "{:.2f}")} | {hl} / {hw} ({hr} runs) | {es} | {re_:.0f} | {jp:.1f} |')
open(os.path.join(root, 'ablation_table.md'), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
