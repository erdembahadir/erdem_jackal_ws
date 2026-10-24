#!/usr/bin/env python3
"""Per-run bias (mean) and std of the robot error (ground truth minus setpoint) and of the estimate error (estimate minus ground truth) in the metric window.
usage: python3 bias_split.py [ctrl=pid] [source=estimate] -> bias_split_<ctrl>_<source>.md.  Sets: v1 (matrix, x0 = 0), v1.1 (timing_fix, x0 = 0), v1.2 (x0 = 0.03).
Estimate error: estimate x (treadmill frame) minus Gazebo x, both absolute.  RMS^2 = bias^2 + std^2."""
import glob
import json
import os
import sys

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
base = os.path.join(here, '..')
D = os.path.expanduser('~/erdem_jackal_data/baseline_v1/')
ctrl = sys.argv[1] if len(sys.argv) > 1 else 'pid'
src = sys.argv[2] if len(sys.argv) > 2 else 'estimate'
T_BELT = 1.0
SETS = (('v1', 'matrix', 0.0), ('v1.1', 'timing_fix', 0.0), ('v1.2', 'v1.2', 0.03))
ORDER = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'steady_belt0.3_inc6', 'steady_belt0.5_inc6', 'steady_belt0.8_inc6',
         'step_0.3_to_0.8', 'step_0.8_to_0.3', 'stop_0.8_to_0', 'push_longitudinal_belt0.5', 'push_lateral_belt0.5']


def stats(sub, x0, scen):
    out = []
    for f in sorted(glob.glob(os.path.join(base, sub, 'csv', f'{scen}_{ctrl}_{src}_r?.json'))):
        tag = os.path.basename(f)[:-5]
        j = json.load(open(f))
        v0 = j['belt0']
        t_meas = T_BELT + v0 / 0.5 + 3.0
        g = np.loadtxt(D + f'{sub}/csv/{tag}.csv', delimiter=',', skiprows=1)
        e = np.load(D + f'{sub}/csv/{tag}_x.npz', allow_pickle=True)['est']      # sim time (rel.), stamp, x, y, yaw, ...
        gx_rel = g[:, 1]                                                         # error to the setpoint (v1.2) / absolute with x0 = 0
        sel = g[:, 0] >= t_meas
        gt_x = gx_rel[sel]
        et = e[:, 0]
        m = et >= t_meas
        gt_abs_at_e = np.interp(et[m], g[:, 0], gx_rel + x0)
        err_e = e[m, 2] - gt_abs_at_e
        out.append((gt_x.mean(), gt_x.std(), err_e.mean(), err_e.std()))
    return np.array(out) * 1e3


rows = ['| scenario | set | robot error bias [mm] | robot error std [mm] | robot RMS [mm] | estimate error bias [mm] | estimate error std [mm] | per-run bias spread [mm] |', '|---|---|---|---|---|---|---|---|']
for s in ORDER:
    for name, sub, x0 in SETS:
        a = stats(sub, x0, s)
        if not len(a):
            continue
        rms = np.sqrt((a[:, 0] ** 2 + a[:, 1] ** 2).mean())
        rows.append(f'| {s} | {name} | {a[:, 0].mean():+.1f} | {a[:, 1].mean():.1f} | {rms:.1f} | {a[:, 2].mean():+.1f} | {a[:, 3].mean():.1f} | {a[:, 0].std():.1f} |')
open(os.path.join(here, f'bias_split_{ctrl}_{src}.md'), 'w').write('\n'.join(rows) + '\n')
print('\n'.join(rows))
