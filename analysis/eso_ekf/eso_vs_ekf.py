#!/usr/bin/env python3
"""Does the longitudinal ESO re-estimate what the EKF belt-speed feed-forward already provides?   (item 4, 17 Nov 2026)

Plant of the ADRC (adrc_law.hpp): x' = u_x + f,  u_x = v cos(yaw) - ff,  ff = low-passed EKF belt speed (control_debug.ff).
Hence the disturbance the ESO must find is f = ff - vb_true, and z2x (control_debug.i_x) estimates f.
Reference for the belt speed left over after the feed-forward, WITHOUT the EKF:   vb_ref = v_wheel cos(yaw) - dx/dt  (lidar x,
header stamps, 0.5 s moving median/mean, wheel speed = platform/odom), residual  res = vb_ref - ff   ->  ideal ESO:  z2 = -res.
Tests per run, pooled over the belt-start / speed-change windows [t_change - 2, t_change + 15 s] (FTMS speed in /treadmill/state):
  corr(z2, -res)  and lag of the best cross-correlation (z2 later than -res = positive), RMS(z2) / RMS(res),
  and, as the "re-estimates the belt speed" alternative, corr(z2, -(vb_hat - vb_hat before the change)).
python3 eso_vs_ekf.py   (needs the ROS env)"""
import csv, glob, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
import quicklook as q  # noqa: E402

RUNS = ['proto_adrc_10_r1', 'proto_adrc_10_r2', 'proto_adrc_10_r3', 'fast15_adrc_r1', 'rand_adrc_r1', 'box25_adrc_r2', 'box25_adrc_r3', 'box25_adrc_r4']
BAGDIRS = [os.path.expanduser(f'~/erdem_jackal_data/{d}/bags') for d in ('robot_copy_20261111', 'robot_copy_20261113')]
DT = 0.02


def bag_of(label):
    return [g for dd in BAGDIRS for g in sorted(glob.glob(f'{dd}/run_*_{label}')) if os.path.isfile(os.path.join(g, 'metadata.yaml'))][-1]


def mavg(x, n):
    return np.convolve(np.pad(x, (n // 2, n - 1 - n // 2), mode='edge'), np.ones(n) / n, 'valid')


def xcorr_lag(a, b, maxlag=3.0):
    """lag [s] of a relative to b (a(t) ~ b(t - lag)), and corr at that lag"""
    best = (-2, 0.0)
    for k in range(int(-maxlag / DT), int(maxlag / DT) + 1):
        x, y = (a[k:], b[:len(b) - k]) if k >= 0 else (a[:len(a) + k], b[-k:])
        if len(x) < 50 or x.std() < 1e-9 or y.std() < 1e-9:
            continue
        c = np.corrcoef(x, y)[0, 1]
        if c > best[0]:
            best = (c, k * DT)
    return best[1], best[0]


def run(label):
    d, cnt, t0, dur = q.read(bag_of(label))
    dbg = d['/treadmill/control_debug']
    tt = np.array([t - t0 for t, _ in dbg])
    ok = np.array([m.valid and m.controller == 'adrc' and m.supervisor in ('normal', '') and not m.freeze for _, m in dbg])
    z2 = np.array([m.i_x for _, m in dbg]); vbh = np.array([m.v_b_hat for _, m in dbg]); ff = np.array([m.ff for _, m in dbg])
    lp = d['/treadmill/lidar_pose']
    lt = np.array([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec - t0 for _, m in lp]); lv = np.array([m.valid for _, m in lp])
    lx = np.array([m.x for _, m in lp]); lyaw = np.array([m.yaw for _, m in lp])
    lt, lx, lyaw = lt[lv], lx[lv], lyaw[lv]
    od = d[f'{q.NS}/platform/odom']
    ot = np.array([t - t0 for t, _ in od]); ov = np.array([m.twist.twist.linear.x for _, m in od])
    st = d['/treadmill/state']
    stt = np.array([t - t0 for t, _ in st]); sts = np.array([m.speed for _, m in st])
    # grid at 50 Hz over the engaged range
    g = np.arange(tt[ok][0], tt[ok][-1], DT)
    z2g, vbg, ffg = (np.interp(g, tt, a) for a in (z2, vbh, ff))
    okg = np.interp(g, tt, ok.astype(float)) > 0.99
    xd = np.gradient(lx, lt)
    xdg = np.interp(g, lt, mavg(xd, 5))                      # lidar x' (about 0.5 s), at its header stamp
    vw = mavg(np.interp(g, ot, ov), 25)
    vbref = vw * np.cos(np.interp(g, lt, lyaw)) - xdg
    res = vbref - ffg
    # event windows: FTMS speed changes
    ch = [stt[i] for i in range(1, len(sts)) if abs(sts[i] - sts[i - 1]) > 0.02]
    ev = []
    for c in ch:
        if not ev or c - ev[-1] > 3.0:
            ev.append(c)
    msk = np.zeros(len(g), bool)
    for c in ev:
        msk |= (g >= c - 2) & (g <= c + 15)
    msk &= okg
    if msk.sum() < 150:
        return dict(run=label, n_events=len(ev), n=int(msk.sum()))
    a, b = z2g[msk], -res[msk]
    # change of the EKF belt speed (relative to 2 s before the window start of each event)
    dv = np.zeros(len(g))
    for c in ev:
        w = (g >= c - 2) & (g <= c + 15)
        pre = (g >= c - 2) & (g < c)
        if pre.any():
            dv[w] = vbg[w] - np.median(vbg[pre])
    lag, cl = xcorr_lag(a, b)
    return dict(run=label, n_events=len(ev), n=int(msk.sum()), corr_z2_negres=float(np.corrcoef(a, b)[0, 1]), best_lag_s=lag, corr_at_lag=cl,
                rms_z2=float(np.sqrt(np.mean(a ** 2))), rms_res=float(np.sqrt(np.mean(b ** 2))), rms_ratio=float(np.sqrt(np.mean(a ** 2) / np.mean(b ** 2))),
                rms_dvb=float(np.sqrt(np.mean(dv[msk] ** 2))), corr_z2_negdvb=float(np.corrcoef(a, -dv[msk])[0, 1]) if dv[msk].std() > 1e-9 else float('nan'),
                z2_mean=float(a.mean()), res_mean=float(-b.mean()))


if __name__ == '__main__':
    rows = []
    for r in RUNS:
        try:
            rows.append(run(r)); print(rows[-1], flush=True)
        except Exception as e:
            print(r, 'FAILED', repr(e))
    keys = sorted({k for r in rows for k in r}, key=lambda k: (k != 'run', k))
    with open(os.path.join(HERE, 'results', 'eso_vs_ekf.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, keys); w.writeheader(); w.writerows(rows)
