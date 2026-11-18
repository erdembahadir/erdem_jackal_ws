#!/usr/bin/env python3
"""Item 2: relative heading of the two saved reference clouds by 2-D ICP (x, y only, points with z 0.05-1.2 m, trimmed 0.15 m): rotation that maps the 18 Nov cloud onto the 11 Nov cloud.
The reference frame's yaw 0 is the robot's heading when the reference was captured (lidar_localizer: 'capturing reference: 20 scans at target (0.030, 0.000, 0.000 rad)'),
so with the room fixed, a rotation d between the two clouds = change of the reference heading w.r.t. the room (and the belt)."""
import os, numpy as np
from scipy.spatial import cKDTree
def load(p): return np.loadtxt(os.path.expanduser(p), skiprows=11)
A = load('~/erdem_jackal_data/robot_copy_20261111/estimator/treadmill_reference.pcd'); B = load('~/erdem_jackal_data/robot_copy_20261118/estimator/treadmill_reference.pcd')
f = lambda P: P[(P[:, 2] > 0.05) & (P[:, 2] < 1.2), :2]
A2, B2 = f(A), f(B); tr = cKDTree(A2)
th, t = 0.0, np.zeros(2)
for it in range(200):
    c, s = np.cos(th), np.sin(th); Q = B2 @ np.array([[c, s], [-s, c]]) + t          # B rotated by th (ccw) + t
    d, i = tr.query(Q); k = d < 0.15
    # Kabsch on matched pairs (B -> A)
    pb = B2[k]; pa = A2[i[k]]; mb, ma = pb.mean(0), pa.mean(0); H = (pb - mb).T @ (pa - ma); U, S, Vt = np.linalg.svd(H); R = Vt.T @ U.T
    if np.linalg.det(R) < 0: Vt[-1] *= -1; R = Vt.T @ U.T
    th_new = np.arctan2(R[1, 0], R[0, 0]); t_new = ma - R @ mb
    if abs(th_new - th) < 1e-9 and it > 5: break
    th = th_new; Rm = R; t = t_new
print(f'ICP: R maps the 18 Nov cloud onto the 11 Nov cloud: rotation {np.degrees(th):+.3f} deg (ccw), translation {t.round(3)} m, matched {k.sum()} of {len(B2)} points, rms {np.sqrt((d[k]**2).mean())*1e3:.0f} mm')
import csv
rows = [('0.15 (default)', round(float(np.degrees(th)), 3), int(k.sum()), round(float(np.sqrt((d[k]**2).mean())*1e3), 1))]
# bootstrap over wall segments is not meaningful; report sensitivity to the inlier radius
for r in (0.08, 0.15, 0.30):
    th2 = 0.0; t2 = np.zeros(2)
    for it in range(100):
        c, s = np.cos(th2), np.sin(th2); Q = B2 @ np.array([[c, s], [-s, c]]) + t2   # same convention as above
        # recompute properly: transform with R = rot(th2)
        R2 = np.array([[c, -s], [s, c]]); Q = B2 @ R2.T + t2; d, i = tr.query(Q); k = d < r
        pb = B2[k]; pa = A2[i[k]]; mb, ma = pb.mean(0), pa.mean(0); U, S, Vt = np.linalg.svd((pb - mb).T @ (pa - ma)); R = Vt.T @ U.T
        th2 = np.arctan2(R[1, 0], R[0, 0]); t2 = ma - R @ mb
    print(f'  inlier radius {r:.2f} m: rotation {np.degrees(th2):+.3f} deg, matched {k.sum()}'); rows.append((f'{r:.2f}', round(float(np.degrees(th2)), 3), int(k.sum()), ''))
with open('reference_rotation.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['inlier_radius_m', 'rotation_deg_18nov_onto_11nov', 'matched_points', 'rms_mm']); w.writerows(rows)
