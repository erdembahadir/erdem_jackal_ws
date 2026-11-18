#!/usr/bin/env python3
"""Item 2 (camera cross-check): rotation of the robot tag 0 relative to the treadmill reference tag 3 in the drift-run videos (lab_20261118/data/*_tagcam.csv), about the tag-3 vertical (its y) axis,
per run mean / sd / sem against the lidar hold yaw. A precision test only: tag 3's mounting angle on the rail and tag 0's on the robot are unknown (not measured), so only run-to-run changes mean anything."""
import csv, glob, os, numpy as np
from scipy.spatial.transform import Rotation as Rot
W = {'A_r1': (44.5 + 20, 119.5 - 3)}
rows = []
for f in sorted(glob.glob('../lab_20261118/data/drift_*_oakd_tagcam.csv')):
    r = list(csv.DictReader(open(f))); name = os.path.basename(f).split('_oakd')[0]
    a = np.array([[float(x[k]) for k in ('t0_found', 't3_found', 't0_rx_rad', 't0_ry_rad', 't0_rz_rad', 't3_rx_rad', 't3_ry_rad', 't3_rz_rad')] for x in r])
    k = (a[:, 0] == 1) & (a[:, 1] == 1); k &= np.arange(len(a)) > 0.2 * len(a)           # skip the first 20 % (belt start)
    R0 = Rot.from_rotvec(a[k, 2:5]); R3 = Rot.from_rotvec(a[k, 5:8]); rel = (R3.inv() * R0)
    ang = rel.as_euler('YXZ', degrees=True)[:, 0]; ang = (ang + 180) % 360 - 180            # rotation about the tag-3 y axis (vertical), deg
    rows.append((name, int(k.sum()), np.median(ang), ang.std(), ang.std() / np.sqrt(k.sum())))
    print(f'{name:10s} frames {k.sum():5d}  relative yaw about tag-3 vertical: median {np.median(ang):+7.3f} deg, sd {ang.std():.3f} (per frame), sem {ang.std() / np.sqrt(k.sum()):.4f}')
with open('tag_rel_yaw.csv', 'w', newline='') as fo:
    w = csv.writer(fo); w.writerow(['run', 'frames', 'median_deg', 'sd_deg', 'sem_deg']); [w.writerow([r[0], r[1]] + [round(x, 4) for x in r[2:]]) for r in rows]
