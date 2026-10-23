#!/usr/bin/env python3
"""Quick check of the event-driven supervisor: FF_ONLY oracle and PID estimate, flat steady and step rows, v1 / v1.1 / check.
usage: python3 analysis/latency_v1.2/quick_compare.py [CHECK_DIR=analysis/baseline_v1/ev_fix]  -> quick_check_step2.md
Cells: RMS x [mm] mean ± std (3 repeats); 'offset' = RMS x / belt speed [ms] (FF_ONLY oracle, steady rows: the command-path delay seen by the plant);
a metric 'matches' when |difference of the means| <= 2 x pooled std or below the floor (x 1 mm, y 0.3 mm)."""
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

base = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'baseline_v1')
check = sys.argv[1] if len(sys.argv) > 1 else os.path.join(base, 'ev_fix')
S = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'step_0.3_to_0.8', 'step_0.8_to_0.3']
M = (('rms_x_mm', 1), ('max_x_mm', 1), ('rms_y_mm', .3), ('max_y_mm', .3))


def load(d, c, s):
    g = defaultdict(list)
    for f in sorted(glob.glob(os.path.join(d, 'csv', f'*_{c}_{s}_r*.json'))):
        r = json.load(open(f))
        g[r['scenario']].append(r)
    return g


def match(a, b):
    bad = []
    for k, fl in M:
        x, y = np.array([r[k] for r in a]), np.array([r[k] for r in b])
        if abs(x.mean() - y.mean()) > max(2 * np.sqrt((x.std() ** 2 + y.std() ** 2) / 2), fl):
            bad.append(k.replace('_mm', ''))
    return 'all' if not bad else 'not: ' + ', '.join(bad)


out = ['| row | scenario | RMS x v1 | RMS x v1.1 | RMS x check | offset v1 / v1.1 / check [ms] | RMS y v1 / v1.1 / check | check matches v1 | check matches v1.1 |', '|---|---|---|---|---|---|---|---|---|']
for c, s in (('ff_only', 'oracle'), ('pid', 'estimate')):
    A, B, C = load(os.path.join(base, 'matrix'), c, s), load(os.path.join(base, 'timing_fix'), c, s), load(check, c, s)
    for sc in S:
        f = lambda g, k: np.array([r[k] for r in g[sc]])
        cell = lambda g, k, p='{:.1f}': (p + ' ± ' + p).format(f(g, k).mean(), f(g, k).std())
        off = ''
        if c == 'ff_only' and 'steady' in sc:
            v = float(sc.split('belt')[1][:3])
            off = ' / '.join(f'{1e3 * f(g, "rms_x_mm").mean() / 1e3 / v:.0f}' for g in (A, B, C))
        out.append(f'| {c} {s} | {sc} | {cell(A, "rms_x_mm")} | {cell(B, "rms_x_mm")} | {cell(C, "rms_x_mm")} | {off} | '
                   f'{f(A, "rms_y_mm").mean():.2f} / {f(B, "rms_y_mm").mean():.2f} / {f(C, "rms_y_mm").mean():.2f} | {match(A[sc], C[sc])} | {match(B[sc], C[sc])} |')
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'quick_check_step2.md'), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
