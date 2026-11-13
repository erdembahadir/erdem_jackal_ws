#!/usr/bin/env python3
"""Static camera calibration: OAK-D tag position against the lidar pose and the ruler, robot at 3-4 known x positions (belt STOPPED).

OFFLINE, PC only. One OAK-D recording (record_oakd.py --run cal_static) and one robot bag (run_recorder label cal_static) cover all
positions; the robot is moved by hand between them and stands still >= 10 s at each. Positions are found automatically as still
plateaus of the tag; they are matched IN ORDER to --ruler.

    python3 static_cal.py --oakd ~/erdem_jackal_data/ground_truth/cal_static_oakd --bag ~/erdem_jackal_data/bags/run_<time>_cal_static \\
        --ruler 0,100,200,300 --clock-offset 0.0023 [--tag-id 0] [--tag-size 0.100] [--windows 12:22,40:50,...]
    (--lidar-csv t_s,x_m instead of --bag for a bag-less check; --camera-csv robot_tag.csv instead of --oakd for a re-run)

--ruler: robot x in mm along the belt axis, + = the direction of +x of the lidar pose (forward); the same sign as the lidar. Any origin.
--clock-offset: robot - PC [s] from clock_offset.py (robot_time = pc_time + offset). Only used to pick the lidar window of a plateau;
the plateau is still, so a few 10 ms do not matter.

Camera x: the tag centre positions (camera frame, factory intrinsics, solvePnP IPPE_SQUARE, as robot_tag.py) projected on the line
through the plateau means (SVD), signed like the ruler. Prints per position: ruler, camera, lidar (mean, std), and the fits
    lidar = offset + scale * camera,  camera = offset + scale * ruler,  lidar = offset + scale * ruler
with the residual per position (mm). Also the distance of the camera points from the straight line (the robot must be moved straight).
Scale != 1 for the camera is expected from the camera tilt (the camera sees x foreshortened); note it for the belt analysis.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GT = os.path.normpath(os.path.join(HERE, '..', '..', 'docs', 'ground_truth'))


def still_windows(t, p, min_len=8.0, speed_mm_s=3.0, trim=1.0, smooth=0.5):
    """Plateaus where the tag position p (n x 3 [m], NaN = not found) moves < speed_mm_s: [(t0, t1)] trimmed by `trim` s each side."""
    ok = np.isfinite(p).all(1)
    if ok.sum() < 20:
        return []
    dt = np.median(np.diff(t[ok]))
    n = max(3, int(round(smooth / dt)))
    q = np.full_like(p, np.nan)
    idx = np.where(ok)[0]
    k = np.ones(n) / n
    for c in range(3):
        q[idx, c] = np.convolve(np.pad(p[idx, c], (n // 2, n - 1 - n // 2), mode='edge'), k, 'valid')
    h = max(1, int(round(0.5 / dt)))
    v = np.full(len(t), np.inf)
    for i in idx:
        j0, j1 = max(0, i - h), min(len(t) - 1, i + h)
        if np.isfinite(q[j0]).all() and np.isfinite(q[j1]).all() and t[j1] > t[j0]:
            v[i] = 1e3 * np.linalg.norm(q[j1] - q[j0]) / (t[j1] - t[j0])
    still = v < speed_mm_s
    out, i = [], 0
    while i < len(t):
        if still[i]:
            j = i
            while j + 1 < len(t) and (still[j + 1] or (t[j + 1] - t[j] < 0.3 and not np.isfinite(v[j + 1]))):
                j += 1
            if t[j] - t[i] >= min_len:
                out.append((t[i] + trim, t[j] - trim))
            i = j + 1
        else:
            i += 1
    return out


def line_axis(means, ruler):
    """Unit vector of the line through the plateau means, signed so that it increases with the ruler. Returns (u, c0)."""
    M = np.asarray(means, float)
    c0 = M.mean(0)
    u = np.linalg.svd(M - c0, full_matrices=False)[2][0]
    if np.dot(M[-1] - M[0], u) * (ruler[-1] - ruler[0]) < 0:
        u = -u
    return u, c0


def fit(xs, ys):
    """ys = a + b * xs: (a, b, per-point residuals)."""
    b, a = np.polyfit(xs, ys, 1)
    return a, b, ys - (a + b * xs)


def analyse(t_cam, P, t_lid, x_lid_mm, ruler_mm, windows, clock_offset=0.0, fixed_axis=None):
    """t_cam PC time [s], P tag centre [m] (camera frame), t_lid robot time [s], x_lid_mm lidar x [mm]. Returns the report dict."""
    ruler = np.asarray(ruler_mm, float)
    means, rows = [], []
    for (a, b) in windows:
        k = (t_cam >= a) & (t_cam <= b) & np.isfinite(P).all(1)
        l = (t_lid >= a + clock_offset) & (t_lid <= b + clock_offset)
        if k.sum() < 10 or l.sum() < 3:
            raise ValueError(f'window {a:.1f}-{b:.1f}: {int(k.sum())} camera frames, {int(l.sum())} lidar poses (too few)')
        means.append(P[k].mean(0))
        rows.append((P[k], x_lid_mm[l]))
    u_meas, _ = line_axis(means, ruler)              # direction the robot actually moved (the points are on a line)
    if fixed_axis is not None:                     # treadmill frame: x is the belt axis, origin = the frame origin
        u, c0 = np.asarray(fixed_axis, float), np.zeros(3)
    else:
        u, c0 = line_axis(means, ruler)
    cam = np.array([1e3 * np.dot(m - c0, u) for m in means])
    cam_sd = np.array([1e3 * np.std((r[0] - c0) @ u) for r in rows])
    lid = np.array([r[1].mean() for r in rows]); lid_sd = np.array([r[1].std() for r in rows])
    off_line = np.array([1e3 * np.linalg.norm((m - c0) - np.dot(m - c0, u) * u) for m in means])
    res = {'u': u, 'ruler': ruler, 'cam': cam, 'cam_sd': cam_sd, 'lidar': lid, 'lidar_sd': lid_sd, 'off_line': off_line,
           'u_meas': u_meas, 'dir_angle_deg': float(np.degrees(np.arccos(np.clip(abs(np.dot(u_meas, u)), -1, 1)))),
           'lidar_vs_cam': fit(cam, lid), 'cam_vs_ruler': fit(ruler, cam), 'lidar_vs_ruler': fit(ruler, lid), 'windows': list(windows)}
    return res


def report(res):
    L = ['static calibration: %d positions, camera line direction [%+.3f %+.3f %+.3f] (%s)' % (
        (len(res['ruler']),) + tuple(res['u']) + (res.get('frame', 'camera frame, from the motion'),))]
    L.append('  pos  window [s]        ruler [mm]  camera [mm] (std)  lidar [mm] (std)  lidar-fit resid  cam-ruler resid  lidar-ruler resid  off-line [mm]')
    a1, b1, r1 = res['lidar_vs_cam']; a2, b2, r2 = res['cam_vs_ruler']; a3, b3, r3 = res['lidar_vs_ruler']
    for i, (w, r) in enumerate(zip(res['windows'], res['ruler'])):
        L.append(f'  {i + 1:3d}  {w[0]:7.1f}-{w[1]:6.1f}  {r:10.1f}  {res["cam"][i]:9.2f} ({res["cam_sd"][i]:.2f})  {res["lidar"][i]:9.2f} ({res["lidar_sd"][i]:.2f})  '
                 f'{r1[i]:+14.2f}  {r2[i]:+15.2f}  {r3[i]:+17.2f}  {res["off_line"][i]:12.2f}')
    L.append(f'lidar = {a1:+.2f} mm + {b1:.4f} * camera   (camera - lidar offset {a1:+.2f} mm, scale {b1:.4f}, residual RMS {np.sqrt(np.mean(r1 ** 2)):.2f} mm, max {np.abs(r1).max():.2f})')
    L.append(f'camera = {a2:+.2f} mm + {b2:.4f} * ruler  (camera scale vs ruler {b2:.4f}, residual RMS {np.sqrt(np.mean(r2 ** 2)):.2f} mm)'
             + ('   <- CHECK of the treadmill-frame x: scale should be 1.000, offset = the ruler origin in the treadmill frame' if res.get('frame', '').startswith('treadmill') else ''))
    L.append(f'lidar = {a3:+.2f} mm + {b3:.4f} * ruler   (lidar scale vs ruler {b3:.4f}, residual RMS {np.sqrt(np.mean(r3 ** 2)):.2f} mm)')
    if res.get('frame', '').startswith('treadmill'):
        um = res['u_meas']
        L.append(f'direction the robot moved, in the treadmill frame [{um[0]:+.3f} {um[1]:+.3f} {um[2]:+.3f}]: {res["dir_angle_deg"]:.2f} deg from the frame x axis '
                 f'(z part {np.degrees(np.arcsin(np.clip(um[2], -1, 1))):+.2f} deg = console tilt / camera-frame error or the belt not level; y part '
                 f'{np.degrees(np.arcsin(np.clip(um[1], -1, 1))):+.2f} deg = tag spin / yaw error or the robot not pushed straight; it costs only cos = '
                 f'{np.cos(np.radians(res["dir_angle_deg"])):.4f} in the x scale, so look at the angle, not only at the scale)')
    if len(res['ruler']) < 4:
        L.append('  note: with 3 points the fit has 1 degree of freedom; 4 positions are better')
    return L


def camera_series(oakd, tag_id, tag_size):
    """Tag centre per frame from record_oakd.py output (reuses robot_tag.py's detection). Returns (t_wall [s], P [n x 3, m])."""
    sys.path.insert(0, GT)
    import multiprocessing as mp
    import robot_tag as rt
    rows = list(csv.DictReader(open(os.path.join(oakd, 'frames.csv'))))
    tw = np.array([float(r['t_wall_s']) for r in rows])
    cal = json.load(open(os.path.join(oakd, 'intrinsics.json')))
    offs = rt.frame_offsets(os.path.join(oakd, 'video.mjpeg'))
    n = min(len(offs) - 1, len(rows))
    spans = [(k, int(offs[k]), int(offs[k + 1])) for k in range(n)]
    P = np.full((n, 3), np.nan)
    with mp.Pool(max(1, (os.cpu_count() or 2) // 2), initializer=rt._init,
                 initargs=(os.path.join(oakd, 'video.mjpeg'), cal['K'], cal['dist'], tag_id, tag_size)) as pool:
        for k, r in pool.imap_unordered(rt._work, spans, chunksize=64):
            if r is not None:
                P[k] = r[0]
    return tw[:n], P


def to_treadmill(P, calib):
    """Tag centres [m] from the camera frame to the treadmill frame: p_tm = R^T (p_cam - t)."""
    return (P - calib.t) @ calib.R


def lidar_series(bag):
    """(header stamp [s], x [mm]) of /treadmill/lidar_pose, valid poses only."""
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    from erdem_treadmill_tools.bag_compat import deserialize
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/treadmill/lidar_pose']))
    t, x = [], []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize(data, get_message(types['/treadmill/lidar_pose']), types['/treadmill/lidar_pose'])
        if m.valid:
            t.append(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec); x.append(1e3 * m.x)
    return np.array(t), np.array(x)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--oakd'); ap.add_argument('--camera-csv', help='t_wall_s,x_cam_m,y_cam_m,z_cam_m (robot_tag.csv)')
    ap.add_argument('--bag'); ap.add_argument('--lidar-csv', help='t_s,x_m')
    ap.add_argument('--ruler', required=True, help='comma list of robot x [mm], in the order visited')
    ap.add_argument('--clock-offset', type=float, default=0.0, help='robot - PC [s] (clock_offset.py)')
    ap.add_argument('--windows', help='override: comma list a:b of plateau windows in PC wall seconds from the OAK-D start')
    ap.add_argument('--calib', default=None, help='T_cam_treadmill.json: report the treadmill-frame x (default: ~/erdem_jackal_data/ground_truth/T_cam_treadmill.json if it exists)')
    ap.add_argument('--no-calib', action='store_true')
    ap.add_argument('--tag-id', type=int, default=0); ap.add_argument('--tag-size', type=float, default=0.100)
    a = ap.parse_args(argv)
    ruler = [float(v) for v in a.ruler.split(',')]
    if a.camera_csv:
        d = [r for r in csv.DictReader(open(a.camera_csv))]
        tc = np.array([float(r['t_wall_s']) for r in d])
        P = np.array([[float(r[c]) if r['found'] == '1' else np.nan for c in ('x_cam_m', 'y_cam_m', 'z_cam_m')] for r in d])
    elif a.oakd:
        tc, P = camera_series(os.path.expanduser(a.oakd), a.tag_id, a.tag_size)
    else:
        sys.exit('give --oakd or --camera-csv')
    if a.lidar_csv:
        d = np.loadtxt(a.lidar_csv, delimiter=',', skiprows=1); tl, xl = d[:, 0], 1e3 * d[:, 1]
    elif a.bag:
        tl, xl = lidar_series(os.path.expanduser(a.bag))
    else:
        sys.exit('give --bag or --lidar-csv')
    t0 = tc[0]
    if a.windows:
        w = [tuple(t0 + float(v) for v in s.split(':')) for s in a.windows.split(',')]
    else:
        w = still_windows(tc, P)
    print(f'{len(w)} still plateaus found (tag moves < 3 mm/s for >= 8 s): ' + ', '.join(f'{x - t0:.1f}-{y - t0:.1f} s' for x, y in w))
    if len(w) != len(ruler):
        sys.exit(f'{len(w)} plateaus but {len(ruler)} ruler positions: check the recording or pass --windows a:b,...')
    calib = None
    if not a.no_calib:
        sys.path.insert(0, GT)
        import tagpose as tp
        calib = tp.Calib.load(a.calib or tp.CALIB_DEFAULT)
    if calib is not None:
        P = to_treadmill(P, calib)
        print(f'treadmill frame from {a.calib or tp.CALIB_DEFAULT} (calibrated {calib.stamp})')
    res = analyse(tc, P, tl, xl, ruler, w, a.clock_offset, fixed_axis=(1, 0, 0) if calib is not None else None)
    if calib is not None:
        res['frame'] = 'treadmill frame x'
    res['windows'] = [(x - t0, y - t0) for x, y in w]
    print('\n'.join(report(res)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
