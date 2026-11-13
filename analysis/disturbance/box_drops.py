#!/usr/bin/env python3
"""Box block, OAK-D version of the per-drop table (PC, offline): peak x / y / yaw of the robot tag per drop, recovery to within 5 mm,
barrier yes / no, next to the lidar pose for the same drops.

    python3 box_drops.py --oakd ~/erdem_jackal_data/ground_truth/box25_pid_r2_oakd --bag ~/erdem_jackal_data/bags/run_<time>_box25_pid_r2 \\
        --clock-offset 0.0023 [--marks ~/erdem_jackal_data/disturbance/box25_pid_r2_events.csv] [--drops t1,t2] [--tag-id 0]

Time base: PC wall clock. Robot-clock times (bag) are converted with robot = PC + --clock-offset (clock_offset.py).
Drop times: --drops (PC seconds from the OAK-D start), else the `box_drop` rows of --marks (matched to the first IMU impact within
15 s after the mark), else the IMU impacts of the bag (first strong sample of the high-passed z acceleration, drops.py).

OAK-D series: tag centre and orientation per frame (solvePnP IPPE_SQUARE + LM refinement, factory intrinsics) in the camera frame; x = the
principal direction of the tag-centre motion over the run, y = the second direction, yaw = the angle of the tag's own x axis in the plane
of those two (relative to its median before the drop). Signs are aligned to the lidar pose (correlation over the run), so they follow the
robot's x / y / yaw. Caveats: the camera sees the belt plane obliquely; y comes from a small second principal axis (check the printed
axes); lidar pose can carry a tilt artefact of up to +-50 mm while the robot is tilted (11 Nov), which is why the OAK-D table exists.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'docs', 'ground_truth'))
import drops  # noqa: E402

_G = {}


def _init(path, K, D, tag_id, tag_size):
    import cv2
    import robot_tag as rt
    rt._init(path, K, D, tag_id, tag_size)
    _G['rt'], _G['cv2'] = rt, cv2


def _work(span):
    rt, cv2 = _G['rt'], _G['cv2']
    k, a, b = span
    f = rt._G['f']; f.seek(a)
    img = cv2.imdecode(np.frombuffer(f.read(b - a), np.uint8), cv2.IMREAD_GRAYSCALE)
    if img is None:
        return k, None
    corners, ids, _ = cv2.aruco.detectMarkers(img, rt._G['dict'], parameters=rt._G['prm'])
    if ids is None:
        return k, None
    for c, i in zip(corners, ids.ravel()):
        if int(i) == rt._G['id']:
            c = c.reshape(4, 2).astype(np.float32)
            ok, rv, tv = cv2.solvePnP(rt._G['obj'], c, rt._G['K'], rt._G['D'], flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                rv, tv = cv2.solvePnPRefineLM(rt._G['obj'], c, rt._G['K'], rt._G['D'], rv, tv)
                return k, (tv.ravel(), cv2.Rodrigues(rv)[0][:, 0])       # centre, the tag's x axis in the camera frame
    return k, None


def tag_series(oakd, tag_id=0, tag_size=0.100, workers=None):
    """(t_wall [s], found, centre [n x 3 m], tag x axis [n x 3]) from a record_oakd.py folder."""
    import multiprocessing as mp
    import robot_tag as rt
    rows = list(csv.DictReader(open(os.path.join(oakd, 'frames.csv'))))
    tw = np.array([float(r['t_wall_s']) for r in rows])
    cal = json.load(open(os.path.join(oakd, 'intrinsics.json')))
    offs = rt.frame_offsets(os.path.join(oakd, 'video.mjpeg'))
    n = min(len(offs) - 1, len(rows))
    spans = [(k, int(offs[k]), int(offs[k + 1])) for k in range(n)]
    P = np.full((n, 3), np.nan); X = np.full((n, 3), np.nan)
    with mp.Pool(workers or max(1, (os.cpu_count() or 2) // 2), initializer=_init,
                 initargs=(os.path.join(oakd, 'video.mjpeg'), cal['K'], cal['dist'], tag_id, tag_size)) as pool:
        for k, r in pool.imap_unordered(_work, spans, chunksize=64):
            if r is not None:
                P[k], X[k] = r
    return tw[:n], np.isfinite(P).all(1), P, X


def robot_frame(P, X):
    """x, y [mm] relative to the median, yaw [deg] from tag centres and the tag x axes; also the axes (u, v2, n) in the camera frame."""
    ok = np.isfinite(P).all(1)
    c0 = np.nanmedian(P[ok], axis=0)
    Vt = np.linalg.svd(P[ok] - c0, full_matrices=False)[2]
    u, v2 = Vt[0], Vt[1]
    n = np.cross(u, v2)
    x = np.full(len(P), np.nan); y = x.copy(); yaw = x.copy()
    x[ok] = 1e3 * (P[ok] - c0) @ u
    y[ok] = 1e3 * (P[ok] - c0) @ v2
    yaw[ok] = np.degrees(np.unwrap(np.arctan2(X[ok] @ v2, X[ok] @ u)))
    return x, y, yaw, (u, v2, n)


def align_sign(t, s, tl, sl):
    """+1 / -1 so that s correlates positively with the lidar series sl (both de-meaned, 10 Hz, high-passed by a 10 s median)."""
    g = np.arange(max(t[0], tl[0]), min(t[-1], tl[-1]), 0.1)
    ok = np.isfinite(s)
    a = np.interp(g, t[ok], s[ok]); b = np.interp(g, tl, sl)
    n = 100
    hp = lambda v: v - np.convolve(np.pad(v, (n // 2, n - 1 - n // 2), mode='edge'), np.ones(n) / n, 'valid')
    return 1.0 if np.corrcoef(hp(a), hp(b))[0, 1] >= 0 else -1.0


def read_bag(bag):
    import quicklook as q
    d, cnt, t0, dur = q.read(bag)
    lp = d['/treadmill/lidar_pose']
    imu = d[f'{q.NS}/sensors/imu_0/data']
    ev = [(t, m.data) for t, m in d['/treadmill/supervisor_event']]
    st = [(t, m.speed) for t, m in d['/treadmill/state']]
    on = [t for t, v in st if v > 0.05]
    return {'belt': (on[0], on[-1]) if on else None, 'lid_t': np.array([t for t, m in lp]), 'lid': np.array([[1e3 * m.x, 1e3 * m.y, np.degrees(m.yaw)] for _, m in lp]),
            'imu_t': np.array([t for t, _ in imu]), 'az': np.array([m.linear_acceleration.z for _, m in imu]), 'events': ev, 't0': t0}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--oakd', required=True); ap.add_argument('--bag')
    ap.add_argument('--marks'); ap.add_argument('--drops'); ap.add_argument('--clock-offset', type=float, default=0.0)
    ap.add_argument('--tag-id', type=int, default=0); ap.add_argument('--tag-size', type=float, default=0.100)
    ap.add_argument('--tol', type=float, default=5.0)
    a = ap.parse_args(argv)
    oakd = os.path.expanduser(a.oakd)
    tw, found, P, X = tag_series(oakd, a.tag_id, a.tag_size)
    print(f'{os.path.basename(oakd.rstrip("/"))}: {len(tw)} frames, tag {a.tag_id} found {100 * found.mean():.1f} %')
    x, y, yaw, (u, v2, nrm) = robot_frame(P, X)
    print(f'axes in the camera frame: x [{u[0]:+.3f} {u[1]:+.3f} {u[2]:+.3f}], y [{v2[0]:+.3f} {v2[1]:+.3f} {v2[2]:+.3f}], normal [{nrm[0]:+.3f} {nrm[1]:+.3f} {nrm[2]:+.3f}]')
    bag = read_bag(os.path.expanduser(a.bag)) if a.bag else None
    off = a.clock_offset
    bt, bn, lidar_rows = [], [], None
    if bag:
        tl = bag['lid_t'] - off                                  # PC time
        for k, nm in enumerate(('x', 'y', 'yaw')):
            sg = align_sign(tw, (x, y, yaw)[k], tl, bag['lid'][:, k])
            if sg < 0:
                (x, y, yaw)[k][:] *= -1
            print(f'  {nm}: sign {"+" if sg > 0 else "-"} (aligned to the lidar pose)')
        for t, m in bag["events"]:
            if m.startswith('barrier'):
                bt.append(t - off); bn.append(m.split(',', 1)[-1])
        ti = bag['imu_t'] - off
        impacts = [e[0] for e in drops.imu_events(ti, bag['az'])]
        if bag['belt']:                                          # not the belt start or the stop
            impacts = [v for v in impacts if bag['belt'][0] - off + 10.0 <= v <= bag['belt'][1] - off - 3.0]
    else:
        impacts = []
    t_start = tw[0]
    if a.drops:
        ev = [t_start + float(v) for v in a.drops.split(',')]; how = '--drops'
    elif a.marks:
        mk = [float(r['t_wall_s']) for r in csv.DictReader(open(os.path.expanduser(a.marks))) if r['label'] == 'box_drop']
        m = drops.impacts_from_marks(mk, impacts)
        ev = [t for t, _ in m]; how = f'marks ({sum(1 for _, f in m if f)} of {len(m)} matched to an IMU impact; the others at the mark time)'
    else:
        ev = impacts; how = 'IMU impacts'
    print(f'{len(ev)} drops from {how}: ' + ', '.join(f'{v - t_start:.1f} s' for v in ev))
    if not ev:
        return 1
    print(f'\nOAK-D robot tag (t from the OAK-D start, recovery to within {a.tol:.0f} mm):')
    ok = found
    rows = drops.drop_metrics(tw[ok], x[ok], y[ok], yaw[ok], ev, bt, bn, tol=a.tol)
    for r in rows:
        if r:
            r['t'] -= t_start
    print('\n'.join(drops.format_rows(rows, tol=a.tol)))
    if bag:
        print('\nlidar pose, same drops:')
        rl = drops.drop_metrics(tl, bag['lid'][:, 0], bag['lid'][:, 1], bag['lid'][:, 2], ev, bt, bn, tol=a.tol)
        for r in rl:
            if r:
                r['t'] -= t_start
        print('\n'.join(drops.format_rows(rl, tol=a.tol)))
        print(f'\nbarrier fired in the run: {"YES " + ", ".join(sorted(set(bn))) if bn else "no"}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
