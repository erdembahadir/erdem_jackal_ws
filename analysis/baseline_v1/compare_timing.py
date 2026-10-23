#!/usr/bin/env python3
"""Timing fixes: all four rows (FF_ONLY / PID x estimate / oracle), pid-baseline-v1 (matrix/) vs after the timing fixes (timing_fix/).
usage: python3 analysis/baseline_v1/compare_timing.py   -> timing_fix_vs_v1.md
A metric 'matches' when |difference of the means| <= 2 x pooled repeat std (population std over 3 repeats) or below an absolute floor
(RMS/max x: 1 mm, RMS/max y: 0.3 mm); the floors keep two near-identical sets of repeats with tiny spread from being flagged."""
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
# usage: compare_timing.py [OLD_DIR NEW_DIR OUT.md]   default: matrix (v1) vs timing_fix (v1.1) -> timing_fix_vs_v1.md
OLD, NEW, OUTF = (sys.argv[1:4] if len(sys.argv) >= 4 else ('matrix', 'timing_fix', 'timing_fix_vs_v1.md'))
ORDER = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'steady_belt0.3_inc6', 'steady_belt0.5_inc6',
         'steady_belt0.8_inc6', 'step_0.3_to_0.8', 'step_0.8_to_0.3', 'stop_0.8_to_0', 'push_longitudinal_belt0.5', 'push_lateral_belt0.5']
METRICS = (('rms_x_mm', 1.0), ('max_x_mm', 1.0), ('rms_y_mm', 0.3), ('max_y_mm', 0.3))


def load(d, ctrl='pid', src='estimate'):
    g = defaultdict(list)
    for f in sorted(glob.glob(os.path.join(here, d, 'csv', f'*_{ctrl}_{src}_r*.json'))):
        r = json.load(open(f))
        g[r['scenario']].append(r)
    return g


out, allok = [], True
for ctrl, src in (('pid', 'estimate'), ('pid', 'oracle'), ('ff_only', 'estimate'), ('ff_only', 'oracle')):
    a, b = load(OLD, ctrl, src), load(NEW, ctrl, src)
    out += [f'### {ctrl} / {src}', '',
            '| scenario | n | RMS x old → new [mm] | max x old → new [mm] | RMS y old → new [mm] | max y old → new [mm] | holds / estops old → new | rejected scans new | matches |',
            '|---|---|---|---|---|---|---|---|---|']
    for s in ORDER:
        ra, rb = a.get(s, []), b.get(s, [])
        if not rb:
            continue
        cells, ok = [], True
        for k, floor in METRICS:
            x, y = np.array([r[k] for r in ra]), np.array([r[k] for r in rb])
            d = abs(x.mean() - y.mean())
            pooled = np.sqrt((x.std() ** 2 + y.std() ** 2) / 2)
            good = d <= max(2 * pooled, floor)
            ok &= good
            cells.append(f'{x.mean():.1f} ± {x.std():.1f} → {y.mean():.1f} ± {y.std():.1f}' + ('' if good else ' ✗'))
        allok &= ok
        ho = lambda rs: f"{sum(r.get('hold_events', 0) for r in rs)} / {sum(r.get('estop_events', 0) for r in rs)}"
        rej = sum(r.get('rej_icp_invalid', 0) + r.get('rej_gate_chi2', 0) + r.get('rej_stale_scan', 0) for r in rb)
        out.append(f'| {s} | {len(rb)} | ' + ' | '.join(cells) + f' | {ho(ra)} → {ho(rb)} | {rej} | {"yes" if ok else "NO"} |')
    out.append('')
out.append('All rows match.' if allok else 'Some rows differ (✗) beyond the repeat spread.')
open(os.path.join(here, OUTF), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
