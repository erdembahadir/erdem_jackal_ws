#!/usr/bin/env python3
"""ICP quality and degeneracy at a taught pose: fitness, inlier ratio, inliers, rejected scans, Hessian eigenvalues (per inlier, ascending), estimator RMS error.
usage: python3 icp_at_pose.py DIR_A [DIR_B ...]   (json dirs, e.g. analysis/baseline_v1/timing_fix analysis/baseline_v1/x0_check); data dirs under
~/erdem_jackal_data/baseline_v1/<name>.  Eigenvalue columns need recordings made after the recorder stored them (otherwise '-').  -> icp_at_pose.md"""
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
rows = ['| set | x0 [m] | scenario | n | fitness [mm] mean / max | inlier ratio min | inliers min | invalid / total scans | est RMS error x / y [mm] | Hessian eig per inlier (min over scans: e1 / e2 / e3) |', '|---|---|---|---|---|---|---|---|---|---|']
for d in sys.argv[1:]:
    name = os.path.basename(d.rstrip('/'))
    g = defaultdict(list)
    for f in sorted(glob.glob(os.path.join(d, 'csv', '*_pid_estimate_r?.json'))):
        g[json.load(open(f))['scenario']].append(f)
    for sc, fs in g.items():
        fit, ir, ni, inv, tot, ex, ey, eig = [], [], [], 0, 0, [], [], []
        for f in fs:
            j = json.load(open(f))
            ex.append(j.get('est_rms_x_mm', np.nan)); ey.append(j.get('est_rms_y_mm', np.nan))
            npz = os.path.expanduser(f'~/erdem_jackal_data/baseline_v1/{name}/csv/' + os.path.basename(f)[:-5] + '_x.npz')
            if not os.path.exists(npz):
                continue
            L = np.load(npz, allow_pickle=True)['lidar']
            inv += int((L[:, 2] < 0.5).sum()); tot += len(L)
            fit += list(L[:, 3]); ir += list(L[:, 4]); ni += list(L[:, 5])
            if L.shape[1] >= 11:
                eig.append(L[:, 8:11].min(axis=0))
        e = ' / '.join(f'{v:.2f}' for v in np.min(eig, axis=0)) if eig else '-'
        x0 = json.load(open(fs[0])).get('x0', 0.0)
        rows.append(f'| {name} | {x0:.2f} | {sc} | {len(fs)} | {1e3 * np.mean(fit):.1f} / {1e3 * np.max(fit):.1f} | {np.min(ir):.2f} | {int(np.min(ni))} | {inv} / {tot} | '
                    f'{np.nanmean(ex):.1f} / {np.nanmean(ey):.1f} | {e} |')
open(os.path.join(here, 'icp_at_pose.md'), 'w').write('\n'.join(rows) + '\n')
print('\n'.join(rows))
