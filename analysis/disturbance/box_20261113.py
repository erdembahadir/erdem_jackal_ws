#!/usr/bin/env python3
"""Box block of 13 Nov 2026 (drops from the LEFT, lengthwise): OAK-D robot tag (treadmill frame, ground truth) against the lidar pose and the EKF estimate,
per drop, normal-mode impacts only. Writes analysis/disturbance/results/box_20261113.md.   python3 box_20261113.py [--clock-offset -0.002]

Per run: drop = IMU impact (drops.imu_events, belt window b0+10 .. b1-3 s, first strong sample). NORMAL-MODE impact = supervisor state `normal` for the 2 s before
the impact and no fault / hold / estop event before it in the run. Per drop, relative to the median of the 5-1 s before the impact: signed peak of x, y [mm] and
yaw [deg] in [impact, min(next impact - 0.5, impact + 10 s)] for the camera, the lidar pose and the EKF estimate; recovery to 5 mm (camera); barrier events in the
window. Camera time = PC wall clock, robot time = PC + offset.
"""
import argparse
import csv
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
import drops  # noqa: E402
import quicklook as q  # noqa: E402

BAGDIRS = [os.path.expanduser(f'~/erdem_jackal_data/{d}/bags') for d in ('robot_copy_20261113', 'robot_copy_20261111', 'robot_copy_20261114', 'robot_copy_20261115')] + \
    [os.path.expanduser('~/erdem_jackal_data/bags')]
GT = os.path.expanduser('~/erdem_jackal_data/ground_truth')
RUNS = ['box25_adrc_r2', 'box25_adrc_r3', 'box25_pid_r2', 'box25_pid_r3', 'box25_smc_r2']
WIN = 10.0


def load(label, off):
    bag = [g for dd in BAGDIRS for g in sorted(glob.glob(f'{dd}/run_*_{label}')) if os.path.isfile(os.path.join(g, 'metadata.yaml'))][-1]     # a repeated label: the last bag (earlier ones are false starts)
    d, cnt, t0, dur = q.read(bag)
    T = lambda tp: np.array([t - t0 for t, _ in d[tp]])
    lp, es = d['/treadmill/lidar_pose'], d['/treadmill/estimate']
    ok = np.array([m.valid for _, m in lp])
    R = {'t0': t0, 'lid_t': T('/treadmill/lidar_pose')[ok], 'lid': np.array([[1e3 * m.x, 1e3 * m.y, np.degrees(m.yaw)] for _, m in lp])[ok],
         'est_t': T('/treadmill/estimate'), 'est': np.array([[1e3 * m.x, 1e3 * m.y, np.degrees(m.yaw)] for _, m in es]),
         'imu_t': T(f'{q.NS}/sensors/imu_0/data'), 'az': np.array([m.linear_acceleration.z for _, m in d[f'{q.NS}/sensors/imu_0/data']]),
         'sup_t': T('/treadmill/supervisor_status'), 'sup': np.array([m.data.split(',')[0] for _, m in d['/treadmill/supervisor_status']]),
         'ev': [(t - t0, m.data) for t, m in d['/treadmill/supervisor_event']]}
    R['cmd_t'] = T('/treadmill/cmd_vel_raw')
    R['cmd'] = np.array([[m.twist.linear.x, m.twist.angular.z] for _, m in d['/treadmill/cmd_vel_raw']])
    qq = np.array([[m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w] for _, m in d[f'{q.NS}/sensors/imu_0/data']])
    R['imu_rp'] = np.degrees(np.column_stack([np.arctan2(2 * (qq[:, 3] * qq[:, 0] + qq[:, 1] * qq[:, 2]), 1 - 2 * (qq[:, 0] ** 2 + qq[:, 1] ** 2)),
                                              np.arcsin(np.clip(2 * (qq[:, 3] * qq[:, 1] - qq[:, 2] * qq[:, 0]), -1, 1))]))
    st = [(t - t0, m.speed) for t, m in d['/treadmill/state']]
    on = [t for t, v in st if v > 0.05]
    R['belt'] = (on[0], on[-1])
    # camera, robot time (s from the bag start): robot = PC + off
    csvp = f'{GT}/{label}_oakd/tag_pose_treadmill.csv'
    if not os.path.isdir(f'{GT}/{label}_oakd') or (not os.path.isfile(csvp) and os.environ.get('BOX_NO_VIDEO')):
        R['cam_t'] = np.array([0.0, 1.0]); R['cam'] = np.full((2, 3), np.nan); R['cam_rp'] = np.full((2, 2), np.nan)
        R['cam_src'] = 'none (no OAK-D recording)'; found = np.zeros(2, bool)
    elif os.path.isfile(csvp):
        rows = list(csv.DictReader(open(csvp)))
        f = np.array([r['found'] == '1' for r in rows])
        tw = np.array([float(r['t_wall_s']) for r in rows])
        C = np.array([[float(r['x_mm']), float(r['y_mm']), float(r['yaw_deg'])] if r['found'] == '1' else [np.nan] * 3 for r in rows])
        R['cam_t'] = tw[f] + off - t0
        R['cam'] = C[f]
        R['cam_rp'] = np.array([[float(r['roll_deg']), float(r['pitch_deg'])] for r in rows if r['found'] == '1'])
        R['cam_src'] = 'tag_pose_treadmill.csv (treadmill frame)'
    else:                                              # 11 Nov: no calibration; detect the tag in the video, camera frame projected on its two principal motion axes
        import box_drops as bd
        tw, found, P, X = bd.tag_series(f'{GT}/{label}_oakd')
        ok = found
        P = P[ok]; c0 = np.median(P, axis=0)
        Vt = np.linalg.svd(P - c0, full_matrices=False)[2]
        R['cam_t'] = tw[ok] + off - t0
        R['cam'] = np.column_stack([1e3 * (P - c0) @ Vt[0], 1e3 * (P - c0) @ Vt[1], np.zeros(len(P))])
        R['cam_rp'] = np.full((len(P), 2), np.nan)
        found = ok
        R['cam_src'] = 'video, camera frame on the principal axes of the tag motion (no calibration, no yaw / tilt)'
    R['cam_found'] = 0.0 if R['cam_src'].startswith('none') else (float(np.mean(found)) if not os.path.isfile(csvp) else float(f.mean()))
    return R


def axes_from_motion(R):
    if R['cam_src'].startswith('none'):
        return np.array([1.0, 0.0]), np.array([0.0, 1.0]), float('nan'), float('nan')
    """Camera horizontal track (treadmill-frame x, y) -> unit vectors u (along the belt) and v (lateral) from the principal direction of its own motion during the belt run,
    signs chosen to agree with the lidar x / y (sign only). The treadmill frame of the calibration is not verified (static check skipped; the robot tag reads yaw -17 deg at rest),
    so x / y of the camera are not used directly; displacements d = |(dx, dy)| are rotation-invariant."""
    g = np.arange(R['belt'][0], R['belt'][1], 0.1)
    ok = (g > R['cam_t'][0]) & (g < R['cam_t'][-1])
    g = g[ok]
    X = np.column_stack([np.interp(g, R['cam_t'], R['cam'][:, 0]), np.interp(g, R['cam_t'], R['cam'][:, 1])])
    X = X - X.mean(0)
    u = np.linalg.svd(X, full_matrices=False)[2][0]
    hp = lambda v: v - np.convolve(np.pad(v, (25, 24), mode='edge'), np.ones(50) / 50, 'valid')
    lx = np.interp(g, R['lid_t'], R['lid'][:, 0]); ly = np.interp(g, R['lid_t'], R['lid'][:, 1])
    if np.corrcoef(hp(X @ u), hp(lx))[0, 1] < 0:
        u = -u
    v = np.array([-u[1], u[0]])
    if np.corrcoef(hp(X @ v), hp(ly))[0, 1] < 0:
        v = -v
    r_u = np.corrcoef(hp(X @ u), hp(lx))[0, 1]; r_v = np.corrcoef(hp(X @ v), hp(ly))[0, 1]
    return u, v, r_u, r_v


def window_peaks(t, X, te, nxt, win=WIN, u=None, v=None):
    """X [n x 3] = (x, y, yaw) mm / mm / deg. Peaks relative to the median 5-1 s before te: horizontal displacement d, along / lateral (signed, if u, v), yaw, and times."""
    end = te + win if nxt is None else min(te + win, nxt - 0.5)
    pre = (t >= te - 5) & (t <= te - 1); w = (t >= te) & (t <= end)
    if pre.sum() < 5 or w.sum() < 5:
        return None
    n = max(1, int(round(0.5 / np.median(np.diff(t)))))
    Xs = np.column_stack([drops._movmed(X[:, k], n) for k in range(3)])
    base = np.median(Xs[pre], axis=0)
    D = Xs[w] - base
    d = np.hypot(D[:, 0], D[:, 1])
    out = {'d': float(d.max()), 'td': float(t[w][d.argmax()] - te), 'yaw': float(D[np.abs(D[:, 2]).argmax(), 2])}
    if u is not None:
        al, la = D[:, :2] @ u, D[:, :2] @ v
        out['al'] = float(al[np.abs(al).argmax()]); out['la'] = float(la[np.abs(la).argmax()])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--clock-offset', type=float, default=-0.002)
    ap.add_argument('--out', default=os.path.join(HERE, 'results', 'box_20261113.md'))
    a = ap.parse_args()
    rows, L, runinfo = [], [], []
    for lab in RUNS:
        R = load(lab, a.clock_offset)
        u, v, ru, rv = axes_from_motion(R)
        imp = [e[0] for e in drops.imu_events(R['imu_t'], R['az'])]
        imp_all = list(imp)
        imp = [x for x in imp if R['belt'][0] + 10 <= x <= R['belt'][1] - 8]           # not the belt start, not the console STOP response
        bt = [t for t, m in R['ev'] if m.startswith('barrier')]; bn = [m.split(',', 1)[-1] for t, m in R['ev'] if m.startswith('barrier')]
        fault_t = [t for t, m in R['ev'] if m.split(',')[0] in ('hold', 'estop', 'fault_track', 'fault_walk', 'fault_stopped')]
        runinfo.append((lab, R['cam_found'], u, v, ru, rv, imp_all, imp, R['belt']))
        L.append(f'\n### {lab}: IMU impacts in the box phase {", ".join(f"{x:.1f}" for x in imp)} s (all: {", ".join(f"{x:.1f}" for x in imp_all)}; belt {R["belt"][0]:.0f}-{R["belt"][1]:.0f} s); '
                 f'camera found {100 * R["cam_found"]:.0f} %; belt axis in the treadmill-frame xy [{u[0]:+.2f} {u[1]:+.2f}] (r with lidar x {ru:+.2f}), lateral r with lidar y {rv:+.2f}')
        L.append('| # | t [s] | supervisor | normal-mode | camera d / along / lateral [mm], yaw [deg] | lidar d / along / lateral, yaw | estimate d | barrier in window |')
        L.append('|---|---:|---|---|---|---|---|---|')
        for i, te in enumerate(imp):
            nxt = imp[i + 1] if i + 1 < len(imp) else None
            k = (R['sup_t'] >= te - 2) & (R['sup_t'] <= te)
            states = sorted(set(R['sup'][k])) if k.any() else ['?']
            normal = states == ['normal'] and not any(f < te for f in fault_t)
            mc = window_peaks(R['cam_t'], R['cam'], te, nxt, u=u, v=v)
            # the lidar and the estimate in the camera's axes (same u, v: the lidar frame is the treadmill frame, so rotate the camera axes into it by the sign / axis alignment only)
            ml = window_peaks(R['lid_t'], R['lid'], te, nxt, u=np.array([1.0, 0.0]), v=np.array([0.0, 1.0]))
            me = window_peaks(R['est_t'], R['est'], te, nxt, u=np.array([1.0, 0.0]), v=np.array([0.0, 1.0]))
            if None in (mc, ml, me):
                continue
            wend = te + WIN if nxt is None else min(te + WIN, nxt - 0.5)
            bar = sorted({n for t, n in zip(bt, bn) if te - 1 <= t <= wend})
            L.append(f'| {i + 1} | {te:.1f} | {",".join(states)} | {"YES" if normal else "no"} | {mc["d"]:.0f} / {mc["al"]:+.0f} / {mc["la"]:+.0f}, {mc["yaw"]:+.1f} | '
                     f'{ml["d"]:.0f} / {ml["al"]:+.0f} / {ml["la"]:+.0f}, {ml["yaw"]:+.1f} | {me["d"]:.0f} | {",".join(bar) or "-"} |')
            rows.append({'run': lab, 'ctrl': lab.split('_')[1], 'normal': normal, 'cam': mc, 'lid': ml, 'est': me, 'bar': bool(bar), 'te': te})
    out = ['# Box block 13 Nov 2026: OAK-D (ground truth) against lidar pose and EKF estimate\n',
           'Drops from the LEFT, long box 300x120x25 mm lengthwise, left wheel track, 1.0 km/h; ADRC r2 / r3, PID r2 / r3, SMC r2. Events are IMU impacts (first strong sample of the high-passed z '
           'acceleration) inside the belt run, not the belt start and not the last 8 s before the end of the belt (the console STOP response is itself an impact); no marker files exist for these runs, so '
           'a "drop" is not separated from the second hit of the same box (impacts come in pairs ~5 s apart: wheel on the box, box off the wheel, probably). Per event the signed / absolute peaks relative '
           f'to the median of the 5-1 s before, in the window up to the next impact or {WIN:.0f} s, 0.5 s median filter.\n',
           '**Reading the camera.** The treadmill frame of `T_cam_treadmill` (19:40, reference ID 3 on the front wall) was NOT checked (static check skipped) and the robot tag reads a yaw of about -17 deg at rest, '
           'so the frame axes are rotated against the belt. Therefore: d = |(dx, dy)| (rotation invariant, needs only the scale, tag 100 mm) is the main camera number; "along" / "lateral" use the principal axis of '
           'the camera\'s own horizontal motion during the belt run (sign from the lidar, sign only); the camera yaw is not trusted (see below). Camera time = PC wall clock, robot = PC '
           f'{a.clock_offset * 1e3:+.1f} ms. Camera tag found in 80-88 % of frames (gaps when the box / people hide it); reference jitter ID 3 at 2.6 m about 33 mm, which does not enter a static calibration but limits its accuracy '
           '(rotation 2.9 deg per frame, about 0.1-0.3 deg of the mean).\n',
           '**NORMAL-MODE** = supervisor `normal` for 2 s before the impact and no fault / hold / estop event earlier in the run.\n']
    out += L
    out.append('\n## Per controller, NORMAL-MODE events (camera = ground truth)\n')
    out.append('| ctrl | n | camera d mean [mm] | lidar d mean | estimate d mean | lidar / camera d | camera lateral mean abs | lidar lateral mean abs | camera yaw mean abs [deg] | lidar yaw mean abs |')
    out.append('|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|')
    for c in ('adrc', 'pid', 'smc'):
        rr = [r for r in rows if r['ctrl'] == c and r['normal']]
        if not rr:
            out.append(f'| {c} | 0 | - | - | - | - | - | - | - | - |'); continue
        m = lambda k, f: np.mean([abs(r[k][f]) for r in rr])
        out.append(f'| {c} | {len(rr)} | {m("cam", "d"):.0f} | {m("lid", "d"):.0f} | {m("est", "d"):.0f} | {m("lid", "d") / m("cam", "d"):.2f} | {m("cam", "la"):.0f} | {m("lid", "la"):.0f} | '
                   f'{m("cam", "yaw"):.1f} | {m("lid", "yaw"):.1f} |')
    out.append('\nSame, all events of the box phase (including fault_track / after-barrier ones):\n')
    out.append('| ctrl | n | camera d mean | lidar d mean | lidar / camera |')
    out.append('|---|---:|---:|---:|---:|')
    for c in ('adrc', 'pid', 'smc'):
        rr = [r for r in rows if r['ctrl'] == c]
        out.append(f'| {c} | {len(rr)} | {np.mean([r["cam"]["d"] for r in rr]):.0f} | {np.mean([r["lid"]["d"] for r in rr]):.0f} | '
                   f'{np.mean([r["lid"]["d"] for r in rr]) / np.mean([r["cam"]["d"] for r in rr]):.2f} |')
    open(a.out, 'w').write('\n'.join(out) + '\n')
    print('\n'.join(out))


if __name__ == '__main__':
    main()
