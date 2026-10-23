#!/usr/bin/env python3
"""Stage 3c part 2: how often does the bumpless 'jump' detector (20 mm / 1 deg between consecutive estimate messages) fire?

usage: python3 analysis/stage3c/jump_stats.py DIR [DIR ...] > jump_stats.md     (DIRs hold csv/*_x.npz, e.g. diag, ablation/E)
Replays the detector on the recorded /treadmill/estimate stream (valid messages only, like the node) per phase:
  start-up (t < 4 s) | belt at constant speed | event window (event .. event+3 s, steps / stops / pushes) | rest
and lists the message-to-message jump size (median / p99 / max) and the detections the controller node itself counted.
"""
import glob
import json
import os
import sys

import numpy as np

POS, YAW = 0.020, np.radians(1.0)
T_EVENT = 8.0
rows = []
for d in sys.argv[1:]:
    for f in sorted(glob.glob(os.path.join(d, 'csv', '*_x.npz'))):
        tag = os.path.basename(f)[:-6]
        z = np.load(f, allow_pickle=True)
        E, D = z['est'], z['dbg']
        meta = json.load(open(f[:-6] + '.json'))
        v = E[E[:, 6] > 0.5]
        dp = np.hypot(np.diff(v[:, 2]), np.diff(v[:, 3]))
        dy = np.abs(np.remainder(np.diff(v[:, 4]) + np.pi, 2 * np.pi) - np.pi)
        t = v[1:, 0]
        fire = (dp > POS) | (dy > YAW)
        kind = meta['kind']
        phases = {'start-up': t < 4.0}
        if kind == 'steady':
            phases['steady belt'] = t >= 4.0
        else:
            phases['before event'] = (t >= 4.0) & (t < T_EVENT)
            phases['event +0..3 s'] = (t >= T_EVENT) & (t < T_EVENT + 3.0)
            phases['after'] = t >= T_EVENT + 3.0
        for name, m in phases.items():
            if m.sum() == 0:
                continue
            rows.append((os.path.relpath(d), tag, name, int(m.sum()), int(fire[m].sum()),
                         np.median(dp[m]) * 1e3, np.percentile(dp[m], 99) * 1e3, dp[m].max() * 1e3,
                         np.degrees(dy[m].max())))
        rows.append((os.path.relpath(d), tag, 'node counted', len(D), int(D[-1, 10] - D[0, 10]), np.nan, np.nan, np.nan, np.nan))
print('| dir | run | phase | msgs | detector fires | median step [mm] | p99 [mm] | max [mm] | max [deg] |')
print('|---|---|---|---|---|---|---|---|---|')
for r in rows:
    print('| ' + ' | '.join(str(x) if isinstance(x, (str, int)) else ('-' if np.isnan(x) else f'{x:.2f}') for x in r) + ' |')
