#!/usr/bin/env python3
"""Item 2: belt-axis heading in the reference clouds. For each treadmill_reference.pcd, the angle theta (deg, +ccw about z, relative to the cloud x axis) at which the points'
projection on the normal of direction theta is sharpest (sum of squared 5 mm histogram counts), i.e. the direction of the long straight structures (belt sides, rails, frame).
Searched +-4 deg around the cloud x axis and around the y axis, 0.005 deg steps, for several height bands. Output refaxis.csv."""
import csv, sys
import numpy as np
FILES = {'11 Nov (used 11 and 13 Nov)': '~/erdem_jackal_data/robot_copy_20261111/estimator/treadmill_reference.pcd',
         '18 Nov (final, saved 16:14:56 UTC)': '~/erdem_jackal_data/robot_copy_20261118/estimator/treadmill_reference.pcd'}
import os
def load(p): return np.loadtxt(os.path.expanduser(p), skiprows=11)
def sharp(P, th, bin_=0.005):
    n = np.array([-np.sin(th), np.cos(th)]); q = P[:, :2] @ n
    h, _ = np.histogram(q, bins=np.arange(q.min(), q.max() + bin_, bin_)); return float((h.astype(float) ** 2).sum())
def best(P, centre_deg, half=4.0, step=0.005):
    ths = np.radians(np.arange(centre_deg - half, centre_deg + half + 1e-9, step)); s = np.array([sharp(P, t) for t in ths]); i = int(np.argmax(s))
    # parabolic refinement on 5 points
    a = max(0, i - 3); b = min(len(ths), i + 4); c = np.polyfit(np.degrees(ths[a:b]), s[a:b], 2)
    return np.degrees(ths[i]), (-c[1] / (2 * c[0]) if c[0] < 0 else np.degrees(ths[i])), s[i] / s.mean()
if __name__ == '__main__':
    rows = []
    for name, f in FILES.items():
        P = load(f); z = P[:, 2]
        print(name, P.shape, 'x', P[:, 0].min().round(2), P[:, 0].max().round(2), 'y', P[:, 1].min().round(2), P[:, 1].max().round(2), 'z', np.percentile(z, [1, 50, 99]).round(3))
        for bn, m in [('all', np.ones(len(P), bool)), ('z low third', z < np.percentile(z, 33)), ('z mid third', (z >= np.percentile(z, 33)) & (z < np.percentile(z, 67))), ('z high third', z >= np.percentile(z, 67))]:
            for axn, c in (('x', 0.0), ('y', 90.0)):
                th, thr, r = best(P[m], c); ang = thr - c
                print(f'  {bn:13s} axis {axn}: {ang:+.3f} deg (peak/mean {r:.1f}, grid {th - c:+.3f})'); rows.append((name, bn, axn, int(m.sum()), round(ang, 3), round(r, 2)))
    with open('refaxis.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['reference', 'band', 'axis', 'n_points', 'angle_deg', 'peak_over_mean']); w.writerows(rows)
