#!/usr/bin/env python3
"""Short quality note from a TUM trajectory: path length, extent, speeds, start-end gap (loop closure drift).

usage: python3 quality_note.py trajectory_tum.txt [--loop]   (--loop: the run was meant to end where it started)
"""
import argparse

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('traj')
ap.add_argument('--loop', action='store_true')
a = ap.parse_args()
d = np.loadtxt(a.traj)
t, p, q = d[:, 0], d[:, 1:4], d[:, 4:8]
seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
dt = np.diff(t)
ok = dt > 1e-3
v = seg[ok] / dt[ok]


def yaw(q):
    return np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2))


def rp(q):                                             # roll, pitch
    r = np.arctan2(2 * (q[:, 3] * q[:, 0] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 0] ** 2 + q[:, 1] ** 2))
    pi = np.arcsin(np.clip(2 * (q[:, 3] * q[:, 1] - q[:, 2] * q[:, 0]), -1, 1))
    return r, pi


y = np.unwrap(yaw(q))
r, pi = rp(q)
w = np.abs(np.diff(y)[ok] / dt[ok])
print(f'poses {len(d)}, duration {t[-1] - t[0]:.1f} s, rate {len(d) / (t[-1] - t[0]):.1f} Hz, largest gap between poses {dt.max():.2f} s')
print(f'path length {seg.sum():.2f} m, bounding box {np.round(p.max(0) - p.min(0), 2).tolist()} m')
print(f'linear speed mean {v.mean():.2f} m/s, 95 % {np.percentile(v, 95):.2f}, max {v.max():.2f}; yaw rate 95 % {np.degrees(np.percentile(w, 95)):.0f} deg/s, max {np.degrees(w.max()):.0f} deg/s')
print(f'total yaw turned {np.degrees(y[-1] - y[0]):.0f} deg; roll/pitch range {np.degrees(np.ptp(r)):.1f} / {np.degrees(np.ptp(pi)):.1f} deg; z range {np.ptp(p[:, 2]):.2f} m')
gap = np.linalg.norm(p[-1] - p[0])
dz = p[-1, 2] - p[0, 2]
dyaw = np.degrees(np.arctan2(np.sin(y[-1] - y[0]), np.cos(y[-1] - y[0])))
print(f'start-end gap {gap:.3f} m (z {dz:+.3f} m), heading difference {dyaw:+.1f} deg' + (
    f' -> drift {100 * gap / max(seg.sum(), 1e-9):.2f} % of the path length' if a.loop else ' (not a loop run: not a drift figure)'))
