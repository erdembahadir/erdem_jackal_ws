#!/usr/bin/env python3
"""RMS x / bias / std, initial ground-truth x error and tolerance match for a quick-check set vs v1 and v1.2.
usage: python3 compare_sets.py NEW_DIR [ctrl:source ...] -> prints a table (flat steady and step rows)"""
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

base = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
D = os.path.expanduser('~/erdem_jackal_data/baseline_v1/')
new = sys.argv[1]
combos = sys.argv[2:] or ['ff_only:estimate', 'pid:estimate']
S = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'step_0.3_to_0.8', 'step_0.8_to_0.3']
M = (('rms_x_mm', 1), ('max_x_mm', 1), ('rms_y_mm', .3), ('max_y_mm', .3))


def load(sub, c, s):
    g = defaultdict(list)
    for f in sorted(glob.glob(os.path.join(base, sub, 'csv', f'*_{c}_{s}_r*.json'))):
        r = json.load(open(f))
        g[r['scenario']].append(r)
    return g


def init(sub, c, s, sc):
    v = []
    for f in sorted(glob.glob(D + f'{sub}/csv/{sc}_{c}_{s}_r?.csv')):
        a = np.loadtxt(f, delimiter=',', skiprows=1)
        v.append(1e3 * a[a[:, 0] < 0.9, 1].mean())
    return np.mean(v) if v else float('nan')


def match(a, b):
    bad = []
    for k, fl in M:
        x, y = np.array([r[k] for r in a]), np.array([r[k] for r in b])
        if abs(x.mean() - y.mean()) > max(2 * np.sqrt((x.std() ** 2 + y.std() ** 2) / 2), fl):
            bad.append(k.replace('_mm', ''))
    return 'all' if not bad else ','.join(bad)


print('| row | scenario | RMS x v1 | RMS x v1.2 | RMS x new | init x err v1 / v1.2 / new [mm] | RMS y v1 / v1.2 / new | new vs v1 | new vs v1.2 |')
print('|---|---|---|---|---|---|---|---|---|')
for cs in combos:
    c, s = cs.split(':')
    A, B, C = load('matrix', c, s), load('v1.2', c, s), load(new, c, s)
    for sc in S:
        if sc not in C:
            continue
        f = lambda g, k: np.array([r[k] for r in g[sc]])
        cell = lambda g: f'{f(g, "rms_x_mm").mean():.1f} ± {f(g, "rms_x_mm").std():.1f}'
        print(f'| {c} {s} | {sc} | {cell(A)} | {cell(B)} | {cell(C)} | {init("matrix", c, s, sc):.0f} / {init("v1.2", c, s, sc):.0f} / {init(new, c, s, sc):.0f} | '
              f'{f(A, "rms_y_mm").mean():.2f} / {f(B, "rms_y_mm").mean():.2f} / {f(C, "rms_y_mm").mean():.2f} | {match(A[sc], C[sc])} | {match(B[sc], C[sc])} |')
