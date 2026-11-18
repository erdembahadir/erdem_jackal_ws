#!/usr/bin/env python3
"""Item 5: camera lateral motion of the three 18 Nov box runs. The OAK-D was at a new tripod position (summary.json: camera_moved 1, reference shift 215-225 mm / 8-9 deg against the 13 Nov
calibration), so the live treadmill-frame output (tag_pose_treadmill.csv) is invalid, and tag 3 (reference) relative to tag 0 is too noisy (tag-3-frame component p-p 160 mm; tried, not used).
Here: tag 0 position in the camera frame (tagcam.py poses, data/*_tagcam.csv); the lateral axis is not calibrated for this camera position, so it is the unit vector u (camera frame) that
minimises |lidar y - c u.p| over [impact - 8 s, impact + 6 s] (scale free). Direction is therefore taken from the lidar (correlation reported); the amplitude along u is the camera's own.
Reported per run: p-p, min, max of u.p relative to the 1.5-6 s pre-impact median in the 0.5 s before to 4 s after the impact (EKF / lidar y over the same window for comparison)."""
import csv, numpy as np, sys
sys.path.insert(0, '../lateral'); sys.path.insert(0, '../robot_bringup')
import lat_common as L
OFF = -0.015; out = []
for lab in ('box25_pidslow08_r1', 'box25_pidslow10_r1', 'box25_adrc_r5'):
    R = L.load(lab); t0 = R['t0']; es = R['est']; g = R['gyro']; b0 = R['belt'][0]; timp = g[(np.abs(g[:, 1]) > 0.08) & (g[:, 0] > b0 + 8), 0][0]
    r = list(csv.DictReader(open(f'data/{lab}_oakd_tagcam.csv'))); a = np.array([[float(x[k]) for k in ('t_wall_s', 't0_found', 't0_tx_m', 't0_ty_m', 't0_tz_m')] for x in r]); a = a[a[:, 1] == 1]; tc = a[:, 0] + OFF - t0
    ye = lambda t: np.interp(t, es[:, 0], 1e3 * es[:, 2]); y = ye(tc); sel = (tc > timp - 8) & (tc < timp + 6); P = a[:, 2:5] * 1e3
    X = P[sel] - P[sel].mean(0); yy = y[sel] - y[sel].mean(); c, *_ = np.linalg.lstsq(X, yy, rcond=None); u = c / np.linalg.norm(c); cam = (P - P[sel].mean(0)) @ u; cor = np.corrcoef(cam[sel], yy)[0, 1]
    base = (tc >= timp - 6) & (tc <= timp - 1.5); w = (tc >= timp - 0.5) & (tc <= timp + 4.0); cw = cam[w] - np.median(cam[base]); tl = np.arange(timp - 0.5, timp + 4.0, 0.01); lw = ye(tl) - np.median(ye(np.arange(timp - 6, timp - 1.5, 0.01)))
    out.append(dict(run=lab, corr_with_lidar_y=round(cor, 3), axis_camera_xyz=' '.join(f'{v:+.2f}' for v in u), cam_lat_p2p_mm=round(float(np.ptp(cw)), 1), cam_lat_min_mm=round(float(cw.min()), 1), cam_lat_max_mm=round(float(cw.max()), 1),
                    lidar_y_p2p_mm=round(float(np.ptp(lw)), 1), lidar_y_min_mm=round(float(lw.min()), 1), lidar_y_max_mm=round(float(lw.max()), 1)))
    print(out[-1])
with open('cam_box18.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
