#!/usr/bin/env python3
"""Summarise probe_lidar.py output: scan period / gap distribution in sim and wall time, RTF, CPU."""
import json
import sys

import numpy as np

d = json.load(open(sys.argv[1]))
print(f'== {sys.argv[1]}')
c = np.array(d['clock'])
if len(c) > 10:
    print(f'RTF (clock): {(c[-1,0]-c[0,0])/(c[-1,1]-c[0,1]):.3f} over {c[-1,1]-c[0,1]:.0f} s wall')
for k in ('gz', 'ros', 'pose'):
    a = np.array(d[k])
    if len(a) < 3:
        print(f'{k}: n={len(a)}')
        continue
    ds = np.diff(a[:, 0])
    dw = np.diff(a[:, 1])
    lat = a[:, 1] - a[0, 1] - (a[:, 0] - a[0, 0])        # wall minus sim elapsed (grows if RTF<1)
    print(f'{k:5s} n={len(a):4d} sim-gap median {np.median(ds):.3f} p99 {np.percentile(ds,99):.3f} max {ds.max():.2f} | '
          f'>0.15 s: {np.mean(ds>0.15)*100:.2f} % ({int((ds>0.15).sum())}) | >0.5 s: {int((ds>0.5).sum())} | wall-gap median {np.median(dw):.3f} max {dw.max():.2f}')
pp = np.array(d['pose'])
if len(pp) > 3 and pp.shape[1] > 3:
    print(f'localizer processing ms: median {np.median(pp[:,3]):.0f} p95 {np.percentile(pp[:,3],95):.0f} max {pp[:,3].max():.0f}; receive->publish latency ms: median {np.median(pp[:,4]):.0f} max {pp[:,4].max():.0f}')
if d.get('cpu_cores_gz'):
    print(f'gz CPU cores: mean {np.mean(d["cpu_cores_gz"]):.1f} max {np.max(d["cpu_cores_gz"]):.1f}; loadavg {d["load"]}')
