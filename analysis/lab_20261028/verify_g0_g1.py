"""Offline re-check of the G0, G1 and G1b numbers (lab_results_20261028.md section 3, report 3.5, Table 8 and 5.2) from the raw bags.
The original numbers were computed on the robot with no saved script; this is a new implementation from the notes' definitions.
Bags, ~/erdem_jackal_data/bags/ (checksums: docs/bag_archive.md): run_20261028_133125_g0, run_20261028_133425_g1, run_20261028_133722_g1b.
Source topics:
  G0   /treadmill/lidar_pose: max |x|, |y|, std, drift, latency_ms, seconds of poses, yaw noise; /treadmill/estimate: validity, x std;
       /j100_0948/platform/emergency_stop: e-stop state; platform/joint_states: wheels still
  Drift, G0 and G1x: /treadmill/estimate (valid samples, x and y), window = from the first valid estimate (G0) or the engaged window (G1x)
  G1x  /treadmill/control_debug: errors (ex, ey, eyaw; same values as /treadmill/estimate), mode, saturation, v_cmd, w_cmd, engaged window
       (active cycles); /treadmill/lidar_pose: same errors for comparison, yaw noise; /treadmill/cmd_vel_raw, /j100_0948/cmd_vel,
       platform/cmd_vel: counts, ranges; platform/joint_states: wheels still, net travel; platform/emergency_stop, /treadmill/estop_request
Times: s from bag start, bag receive time.
  python3 analysis/lab_20261028/verify_g0_g1.py
  python3 analysis/lab_20261028/verify_g0_g1.py --diagnose    why the estimate wanders with the robot held still: lidar pose against estimate,
      v_b_hat, spectrum, yaw / levelling, steady-state filter from estimator*.yaml; figures in analysis/lab_20261028/figures/
"""
import collections
import math
import os
import sys

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAGS = os.path.expanduser('~/erdem_jackal_data/bags/')
WHEEL_R, SP = 0.098, 0.03      # diff_4wd / estimator.yaml, control.yaml


def read(name):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=BAGS + name, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out, n = collections.defaultdict(list), collections.Counter()
    while r.has_next():
        topic, data, t = r.read_next()
        n[topic] += 1
        out[topic].append((t * 1e-9, deserialize_message(data, get_message(types[topic]))))
    t0 = rosbag2_py.Info().read_metadata(BAGS + name, 'mcap').starting_time.nanoseconds / 1e9
    return out, n, t0


def stats(v):
    v = np.asarray(v)
    return f'mean {v.mean():+.2f} std {v.std():.2f} min {v.min():+.2f} max {v.max():+.2f} (n {len(v)})'


def engaged_window(d, t0):
    st = d['/treadmill/controller/status']
    on = [t for t, m in st if m.data == 'engaged']
    return (on[0] - t0, on[-1] - t0) if on else None


def section(name, d, n, t0):
    print(f'\n===== {name}: {max(t for v in d.values() for t, _ in v) - t0:.1f} s')
    e = [m.data for _, m in d['/j100_0948/platform/emergency_stop']]
    print(f'emergency_stop: {collections.Counter(e)}')
    print('counts:', {k.split('/')[-1] if 'platform' not in k else k: n[k] for k in ('/j100_0948/cmd_vel', '/j100_0948/platform/cmd_vel', '/treadmill/cmd_vel_raw',
          '/treadmill/supervisor_event', '/treadmill/lidar_rejects')})
    print('estop_request:', [(round(t - t0, 3), m.data) for t, m in d['/treadmill/estop_request']])
    print('status values:', collections.Counter(m.data.split(',')[0] for _, m in d['/treadmill/controller/status']),
          [m.data for _, m in d['/treadmill/controller/status']][-1][:70])


def window(rows, t0, a, b):
    return [(t - t0, m) for t, m in rows if a <= t - t0 <= b]


def drift_report(est, label):
    """est: valid /treadmill/estimate samples of the gate window, as (t [s], msg).  Two separate quantities on the 1 s moving average:
    drift = distance from its mean over the first 2 s of the window (BRINGUP, limit 2 mm); offset = distance from the setpoint."""
    t = np.array([x for x, _ in est])
    xy = 1e3 * np.array([[m.x, m.y] for _, m in est])
    n = int(round(1.0 / np.median(np.diff(t))))
    k = np.ones(n) / n
    ma = np.column_stack([np.convolve(xy[:, i], k, 'valid') for i in (0, 1)])
    tm = t[n - 1:]                     # time of the newest sample in each average
    ref = xy[t < t[0] + 2.0].mean(axis=0)
    drift = np.hypot(*(ma - ref).T)
    i = int(np.argmax(drift))
    off = np.hypot(ma[:, 0] - 1e3 * SP, ma[:, 1])
    print(f'{label}: window {t[-1] - t[0]:.1f} s, {n}-sample 1 s MA; DRIFT peak {drift[i]:.2f} mm at +{tm[i] - t[0]:.1f} s, margin to 2 mm {2 - drift[i]:+.2f} mm, '
          f'first-2 s mean x {ref[0]:+.2f} y {ref[1]:+.2f} mm')
    print(f'{label}: DISTANCE FROM SETPOINT (not drift) peak of the 1 s MA {off.max():.2f} mm')


def g1x(name):
    d, n, t0 = read(name)
    section(name, d, n, t0)
    w = engaged_window(d, t0)
    print(f'engaged (status) {w[0]:.2f} .. {w[1]:.2f} = {w[1] - w[0]:.2f} s')
    # status comes at 2 Hz; the engaged window is the span of the active control cycles
    act = [(t - t0, m) for t, m in d['/treadmill/control_debug'] if m.mode != 'disengaged']
    print(f'first / last active debug {act[0][0]:.3f} {act[-1][0]:.3f}; modes {collections.Counter(m.mode for _, m in act)}; sat_v {sum(m.sat_v for _, m in act)} sat_w {sum(m.sat_w for _, m in act)}; '
          f'valid {100 * np.mean([m.valid for _, m in act]):.1f} %; supervisor {collections.Counter(m.supervisor for _, m in act)}')
    a, b = act[0][0], act[-1][0]
    print('-- errors, control_debug (estimate - setpoint) [mm, deg]:')
    print(' x', stats([1e3 * m.ex for _, m in act])); print(' y', stats([1e3 * m.ey for _, m in act])); print(' yaw', stats([math.degrees(m.eyaw) for _, m in act]))
    lp = window(d['/treadmill/lidar_pose'], t0, a, b)
    print('-- errors, lidar_pose [mm, deg]:')
    print(' x', stats([1e3 * (m.x - SP) for _, m in lp])); print(' y', stats([1e3 * m.y for _, m in lp])); print(' yaw', stats([math.degrees(m.yaw) for _, m in lp]))
    est = window(d['/treadmill/estimate'], t0, a, b)
    print('-- errors, estimate [mm, deg]:')
    print(' x', stats([1e3 * (m.x - SP) for _, m in est])); print(' y', stats([1e3 * m.y for _, m in est])); print(' yaw', stats([math.degrees(m.yaw) for _, m in est]))
    print(f'estimate valid {100 * np.mean([m.valid for _, m in est]):.1f} %')
    drift_report([(t, m) for t, m in est if m.valid], name[-3:].strip('_'))
    print(f'yaw noise, lidar std {np.degrees(np.std([m.yaw for _, m in lp])):.4f} deg; estimate yaw std {np.degrees(np.std([m.yaw for _, m in est])):.4f} deg')
    print('-- commands:')
    print(f' control_debug v {min(m.v_cmd for _, m in act):+.4f} .. {max(m.v_cmd for _, m in act):+.4f}, w {min(m.w_cmd for _, m in act):+.4f} .. {max(m.w_cmd for _, m in act):+.4f}')
    for topic in ('/treadmill/cmd_vel_raw', '/j100_0948/cmd_vel', '/j100_0948/platform/cmd_vel'):
        c = d[topic]
        if c:
            print(f' {topic}: n {len(c)} v {min(m.twist.linear.x for _, m in c):+.4f} .. {max(m.twist.linear.x for _, m in c):+.4f} w {min(m.twist.angular.z for _, m in c):+.4f} .. {max(m.twist.angular.z for _, m in c):+.4f} '
                  f'first {c[0][0] - t0:.2f} last {c[-1][0] - t0:.2f}')
    print('-- wheels while engaged:')
    js = window(d['/j100_0948/platform/joint_states'], t0, a, b)
    t = np.array([x for x, _ in js]); v = np.array([np.mean(m.velocity) * WHEEL_R for _, m in js])
    print(f' joint_states mean of all wheels: |v| < 1 mm/s {100 * np.mean(np.abs(v) < 1e-3):.1f} %, |v| = 0 {100 * np.mean(v == 0):.1f} %; std {1e3 * v.std():.2f} mm/s; net travel by integration {1e3 * np.trapz(v, t):+.2f} mm')
    p0 = np.mean(js[0][1].position); p1 = np.mean(js[-1][1].position)
    print(f' net travel from joint positions {1e3 * (p1 - p0) * WHEEL_R:+.2f} mm')
    vw = np.array([m.v_wheel for _, m in est]); te = np.array([x for x, _ in est])
    print(f' estimate.v_wheel: |v| < 1 mm/s {100 * np.mean(np.abs(vw) < 1e-3):.1f} %; net travel {1e3 * np.trapz(vw, te):+.2f} mm')
    od = window(d['/j100_0948/platform/odom'], t0, a, b); vo = np.array([m.twist.twist.linear.x for _, m in od])
    print(f' platform/odom: |v| < 1 mm/s {100 * np.mean(np.abs(vo) < 1e-3):.1f} %')
    print('-- deadband evidence (wheels still vs commanded speed, control_debug interpolated on joint_states):')
    tc = np.array([x for x, _ in act]); vc = np.array([m.v_cmd for _, m in act])
    vci = np.interp(t, tc, vc)
    moving = np.abs(v) >= 1e-3
    print(f' max |v_cmd| {np.abs(vc).max():.4f} m/s; |v_cmd| 95th pct {np.percentile(np.abs(vc), 95):.4f}; wheels still at |v_cmd| max {np.abs(vci[~moving]).max():.4f} m/s')
    if moving.any():
        print(f' wheels moving at |v_cmd| median {np.median(np.abs(vci[moving])):.4f}, min {np.abs(vci[moving]).min():.4f} m/s; samples moving {moving.sum()} of {len(v)}')
        print(f' of the still samples, |v_cmd| < 5 mm/s: {100 * np.mean(np.abs(vci[~moving]) < 0.005):.1f} %; of all samples {100 * np.mean(np.abs(vci) < 0.005):.1f} %')
        print(f' fraction still with |v_cmd| < 5 mm/s {100 * np.mean(~moving[np.abs(vci) < 0.005]):.1f} %, 5-10 mm/s {100 * np.mean(~moving[(np.abs(vci) >= 0.005) & (np.abs(vci) < 0.01)]):.1f} % (n {((np.abs(vci) >= 0.005) & (np.abs(vci) < 0.01)).sum()}), >= 10 mm/s {100 * np.mean(~moving[np.abs(vci) >= 0.01]) if (np.abs(vci) >= 0.01).any() else float("nan"):.1f} % (n {(np.abs(vci) >= 0.01).sum()})')
    print(f'pose at first active debug: lidar x {lp[0][1].x:+.4f} y {1e3 * lp[0][1].y:+.2f} mm')
    return d, t0


def g0():
    name = 'run_20261028_133125_g0'
    d, n, t0 = read(name)
    section(name, d, n, t0)
    print('bag start UTC', __import__('datetime').datetime.fromtimestamp(t0, __import__('datetime').timezone.utc).strftime('%H:%M:%S.%f'))
    lp = d['/treadmill/lidar_pose']
    print(f'lidar_pose: first {lp[0][0] - t0:.2f} s = UTC', __import__('datetime').datetime.fromtimestamp(lp[0][0], __import__('datetime').timezone.utc).strftime('%H:%M:%S'), f'last {lp[-1][0] - t0:.2f} ({lp[-1][0] - lp[0][0]:.1f} s of poses)')
    print('rejects:', [(round(t - t0, 2), m.data[:90]) for t, m in d['/treadmill/lidar_rejects']])
    est = d['/treadmill/estimate']
    val = [(t, m) for t, m in est if m.valid]
    print(f'estimate: {len(est)} msgs, valid {100 * len(val) / len(est):.1f} %, valid from {val[0][0] - t0:.2f} s; valid % after the first valid {100 * np.mean([m.valid for t, m in est if t >= val[0][0]]):.2f}')
    print(f' yaw noise, lidar std {np.degrees(np.std([m.yaw for _, m in lp])):.4f} deg; estimate x std {1e3 * np.std([m.x for _, m in val]):.2f} mm')
    print(f' lidar |x - x0| > 1 mm {100 * np.mean([abs(1e3 * (m.x - SP)) > 1 for _, m in lp]):.1f} %')
    print(' lidar x', stats([1e3 * m.x for _, m in lp])); print(' lidar y', stats([1e3 * m.y for _, m in lp])); print(' lidar yaw', stats([math.degrees(m.yaw) for _, m in lp]))
    xs = np.array([1e3 * (m.x - SP) for _, m in lp]); ys = np.array([1e3 * m.y for _, m in lp])
    print(f' |x - x0| max {np.abs(xs).max():.2f} mm, |y| max {np.abs(ys).max():.2f} mm; drift x {xs[-20:].mean() - xs[:20].mean():+.2f} y {ys[-20:].mean() - ys[:20].mean():+.2f} mm (last vs first 2 s)')
    drift_report([(t - t0, m) for t, m in val], 'g0')
    lat = np.array([m.latency_ms for _, m in lp])
    print(f' latency_ms mean {lat.mean():.1f} p95 {np.percentile(lat, 95):.1f} max {lat.max():.1f}')
    print(' fitness', stats([m.fitness * 1e3 for _, m in lp]) if hasattr(lp[0][1], 'fitness') else '')
    print(' supervisor', collections.Counter(m.data for _, m in d['/treadmill/supervisor_status']))
    print(' controller', collections.Counter(m.data for _, m in d['/treadmill/controller/status']))
    js = d['/j100_0948/platform/joint_states']; print(f' wheels max |v| {max(abs(np.mean(m.velocity)) * WHEEL_R for _, m in js) * 1e3:.2f} mm/s')
    st = d['/treadmill/state']; print(' FTMS speed', collections.Counter(round(m.speed, 3) for _, m in st))


def corr(a, b):
    return float(np.corrcoef(a, b)[0, 1])


def ma(v, n):
    return np.convolve(v, np.ones(n) / n, 'valid')


def fit_residual(y, x):
    """Least-squares y = a x + b: (a, RMS of the residual)."""
    a, b = np.polyfit(x, y, 1)
    return float(a), float(np.std(y - a * x - b))


def spectrum(t, v):
    """Hann periodogram of the linearly detrended series, 0.01-5 Hz: (dominant frequency, peak / median, share of the power below 0.1, 0.1-1, 1-5 Hz)."""
    dt = np.median(np.diff(t))
    tu = np.arange(t[0], t[-1], dt)
    u = np.interp(tu, t, v)
    u = u - np.polyval(np.polyfit(tu, u, 1), tu)
    p = np.abs(np.fft.rfft(u * np.hanning(len(u)))) ** 2
    f = np.fft.rfftfreq(len(u), dt)
    band = (f >= 0.01) & (f <= 5.0)
    i = np.argmax(p[band])
    total = p[band].sum()
    shares = [p[(f >= a) & (f < b)].sum() / total for a, b in ((0.01, 0.1), (0.1, 1.0), (1.0, 5.01))]
    return f[band][i], p[band][i] / np.median(p[band]), shares


def ekf_config():
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'treadmill', 'erdem_treadmill_estimator', 'config')
    cfg = {}
    for name in ('estimator.yaml', 'estimator_robot.yaml'):
        cfg.update(yaml.safe_load(open(os.path.join(root, name)))['treadmill_ekf']['ros__parameters'])
    return cfg


def replay_1d(tl, xl, r_var, cfg, t_est):
    """The EKF's x / v_b channel (robot still: v = 0, yaw ~ 0) with its Q, driven only by the lidar x: what the filter makes of the lidar alone."""
    dt, sw, pw, sv = 1.0 / cfg['rate'], cfg['sigma_wheel'], cfg.get('position_walk', 0.01), cfg['sigma_vb_walk']
    F = np.array([[1.0, -dt], [0.0, 1.0]])
    Q = np.diag([sw * sw * dt * dt + pw * pw * dt, sv * sv * dt])
    H = np.array([[1.0, 0.0]])
    x, P = np.array([xl[0], 0.0]), np.diag([1e-4, cfg.get('belt_speed_initial_sigma', 0.5) ** 2])
    t, k, out = tl[0], 1, []
    tend = tl[-1]
    while t < tend:
        x, P, t = F @ x, F @ P @ F.T + Q, t + dt
        while k < len(tl) and tl[k] <= t:
            S = (H @ P @ H.T)[0, 0] + r_var[k]
            K = (P @ H.T)[:, 0] / S
            x = x + K * (xl[k] - x[0])
            P = (np.eye(2) - np.outer(K, H)) @ P
            k += 1
        out.append((t, x[0], x[1], P[1, 1]))
    return np.array(out)


def steady_state(cfg, r_var):
    """Steady state of that channel at 10 Hz updates: std of v_b the filter believes, gains, and the std of v_b_hat and x_hat for white lidar noise of 1 mm."""
    dt, sw, pw, sv = 1.0 / cfg['rate'], cfg['sigma_wheel'], cfg.get('position_walk', 0.01), cfg['sigma_vb_walk']
    F1 = np.array([[1.0, -dt], [0.0, 1.0]])
    Q1 = np.diag([sw * sw * dt * dt + pw * pw * dt, sv * sv * dt])
    F, Q = np.eye(2), np.zeros((2, 2))
    for _ in range(int(round(0.1 / dt))):
        F, Q = F1 @ F, F1 @ Q @ F1.T + Q1
    H = np.array([[1.0, 0.0]])
    P = np.eye(2)
    for _ in range(5000):
        Pm = F @ P @ F.T + Q
        K = (Pm @ H.T)[:, 0] / ((H @ Pm @ H.T)[0, 0] + r_var)
        P = (np.eye(2) - np.outer(K, H)) @ Pm
    A = (np.eye(2) - np.outer(K, H)) @ F           # closed loop x+ = A x + K z, stationary covariance for white z of variance 1
    C = np.zeros((2, 2))
    for _ in range(5000):
        C = A @ C @ A.T + np.outer(K, K)
    return math.sqrt(P[1, 1]), K, math.sqrt(C[0, 0]), math.sqrt(C[1, 1])


def diagnose(name, label, cfg, figure=True):
    d, n, t0 = read(name)
    act = [t for t, m in d['/treadmill/control_debug'] if m.mode != 'disengaged']
    est = [(t, m) for t, m in d['/treadmill/estimate'] if m.valid]
    a, b = (act[0], act[-1]) if act else (est[0][0], est[-1][0])
    est = [(t, m) for t, m in est if a <= t <= b]
    lp = [(t, m) for t, m in d['/treadmill/lidar_pose'] if a <= t <= b]
    print(f'\n=========== {label}: {name}, window {b - a:.1f} s, e-stop {set(m.data for _, m in d["/j100_0948/platform/emergency_stop"])}, FTMS {set(round(m.speed, 3) for _, m in d["/treadmill/state"])}')
    tl = np.array([t for t, _ in lp]); xl, yl, yawl = (np.array([getattr(m, c) for _, m in lp]) for c in ('x', 'y', 'yaw'))
    te = np.array([t for t, _ in est]); xe, ye, vb, vw = (np.array([getattr(m, c) for _, m in est]) for c in ('x', 'y', 'belt_speed', 'v_wheel'))
    nl, ne = 10, int(round(1.0 / np.median(np.diff(te))))
    print('-- a. drift metric, separately per axis [mm] (1 s MA against its first-2 s mean):')
    for src, t, x, y, m in (('lidar', tl, xl, yl, nl), ('estimate', te, xe, ye, ne)):
        first = t < t[0] + 2.0
        dx, dy = 1e3 * (ma(x, m) - x[first].mean()), 1e3 * (ma(y, m) - y[first].mean())
        print(f'  {src:8s} x peak {np.abs(dx).max():.2f} (std of MA {dx.std():.2f}), y peak {np.abs(dy).max():.2f} (std of MA {dy.std():.2f}), 2-D peak {np.hypot(dx, dy).max():.2f}; '
              f'raw std x {1e3 * x.std():.2f} y {1e3 * y.std():.2f}')
    white = 1e3 * np.diff(xl).std() / math.sqrt(2)
    print(f'  lidar x: scan-to-scan noise (diff std / sqrt 2) {white:.2f} mm -> white noise alone would give a 1 s MA std {white / math.sqrt(nl):.2f} mm; measured {1e3 * ma(xl, nl).std():.2f} mm')
    white_y = 1e3 * np.diff(yl).std() / math.sqrt(2)
    print(f'  lidar y: scan-to-scan noise {white_y:.2f} mm -> white 1 s MA std {white_y / math.sqrt(nl):.2f} mm; measured {1e3 * ma(yl, nl).std():.2f} mm')
    print('-- c. x_estimate - x_lidar against v_b_hat and its integral:')
    r = np.interp(tl, te, xe) - xl
    I = np.concatenate(([0.0], np.cumsum(0.5 * (vb[1:] + vb[:-1]) * np.diff(te))))
    Il = np.interp(tl, te, I)
    Ild = Il - np.polyval(np.polyfit(tl, Il, 1), tl)
    vbl = np.interp(tl, te, vb)
    print(f'  RMS (x_est - x_lidar) {1e3 * r.std():.2f} mm (mean {1e3 * r.mean():+.2f}); v_b_hat mean {1e3 * vb.mean():+.2f} std {1e3 * vb.std():.2f} mm/s; integral of v_b_hat over the window {1e3 * I[-1]:+.1f} mm, range {1e3 * (I.max() - I.min()):.1f} mm')
    sl, rs = fit_residual(r, Ild)
    print(f'  corr(x_est - x_lidar, detrended integral of v_b_hat) {corr(r, Ild):+.3f}; residual RMS {1e3 * rs:.2f} mm')
    sl, rs = fit_residual(r, vbl)
    print(f'  corr(x_est - x_lidar, v_b_hat) {corr(r, vbl):+.3f}, slope {sl:+.3f} s; residual RMS {1e3 * rs:.2f} mm')
    xed = np.interp(tl, te, xe) - np.interp(tl, te, xe).mean()
    print(f'  corr(x_estimate, -integral of v_b_hat, both detrended) {corr(xed - np.polyval(np.polyfit(tl, xed, 1), tl), -Ild):+.3f}; corr(x_estimate, x_lidar) raw {corr(np.interp(tl, te, xe), xl):+.3f}, 1 s MA {corr(ma(np.interp(tl, te, xe), nl), ma(xl, nl)):+.3f}')
    r_var = np.array([m.covariance[0] for _, m in lp]) + cfg['meas_sigma_floor_xy'] ** 2
    rep = replay_1d(tl, xl, r_var, cfg, te)
    print(f'  replay of the filter on the lidar x alone: RMS against the bag estimate x {1e3 * np.std(np.interp(rep[:, 0], te, xe) - rep[:, 1]):.2f} mm, v_b_hat {1e3 * np.std(np.interp(rep[:, 0], te, vb) - rep[:, 2]):.2f} mm/s; '
          f'corr x {corr(np.interp(rep[:, 0], te, xe), rep[:, 1]):+.3f}, v_b {corr(np.interp(rep[:, 0], te, vb), rep[:, 2]):+.3f}; replay x std {1e3 * rep[:, 1].std():.2f} mm')
    print('-- d. spectrum 0.01-5 Hz (linear detrend, Hann):')
    for src, t, v in (('lidar x', tl, xl), ('estimate x', tl, np.interp(tl, te, xe))):
        f, pk, sh = spectrum(t, v)
        print(f'  {src:10s}: largest bin {f:.3f} Hz, {pk:.0f} x the median bin; power below 0.1 Hz {100 * sh[0]:.0f} %, 0.1-1 Hz {100 * sh[1]:.0f} %, 1-5 Hz {100 * sh[2]:.0f} %')
    print('-- e. yaw and levelling (lidar pose, wander = 1 s MA):')
    w = lambda v: ma(v, nl) - ma(v, nl).mean()
    wx, wy, wyaw = 1e3 * w(xl), 1e3 * w(yl), w(yawl)
    sx, _ = fit_residual(wx, wyaw); sy, _ = fit_residual(wy, wyaw)
    print(f'  lever arm in the config: laser_x 0, laser_y 0, laser_z 0.3445 m (no horizontal lever). yaw wander std {math.degrees(wyaw.std()):.4f} deg')
    print(f'  corr(x wander, yaw wander) {corr(wx, wyaw):+.3f}, y {corr(wy, wyaw):+.3f}; lever arm needed for the x wander std: {wx.std() / 1e3 / wyaw.std():.1f} m, y: {wy.std() / 1e3 / wyaw.std():.1f} m; a 0.3 m lever gives {1e3 * 0.3 * wyaw.std():.3f} mm')
    imu = d['/j100_0948/sensors/imu_0/data']
    ti = np.array([t for t, _ in imu]); acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for _, m in imu])
    tau = 0.5
    g = acc[0].copy(); G = []
    for i in range(len(ti)):
        if i:
            g += min(1.0, (ti[i] - ti[i - 1]) / tau) * (acc[i] - g)
        G.append(g.copy())
    G = np.array(G)
    pitch, roll = np.arctan2(-G[:, 0], np.hypot(G[:, 1], G[:, 2])), np.arctan2(G[:, 1], G[:, 2])
    wp, wr = w(np.interp(tl, ti, pitch)), w(np.interp(tl, ti, roll))
    print(f'  levelling (low-passed accelerometer, tau {tau} s): pitch wander std {math.degrees(wp.std()):.4f} deg, roll {math.degrees(wr.std()):.4f} deg; x from pitch at 0.3445 m would be {1e3 * 0.3445 * wp.std():.3f} mm, y from roll {1e3 * 0.3445 * wr.std():.3f} mm; '
          f'measured wander std x {wx.std():.3f}, y {wy.std():.3f} mm; corr(x, pitch) {corr(wx, wp):+.3f}, corr(y, roll) {corr(wy, wr):+.3f}')
    sxp, rxp = fit_residual(wx, wp); syr, ryr = fit_residual(wy, wr)
    first = (tl[nl - 1:] - tl[nl - 1]) < 2.0
    peak = lambda v: np.abs(v - v[first].mean()).max()
    print(f'  slope x on pitch {sxp * math.pi / 180:+.2f} mm/deg = effective height {abs(sxp) / 1e3:.2f} m, y on roll {syr * math.pi / 180:+.2f} mm/deg = {abs(syr) / 1e3:.2f} m')
    print(f'  with pitch / roll removed (own slope): x wander std {wx.std():.3f} -> {rxp:.3f} mm, y {wy.std():.3f} -> {ryr:.3f} mm; x drift peak {peak(wx):.2f} -> {peak(wx - sxp * wp):.2f} mm, y {peak(wy):.2f} -> {peak(wy - syr * wr):.2f} mm')
    lags = np.arange(-30, 31)
    cc = [corr(wx[max(0, -l):len(wx) - max(0, l)], wp[max(0, l):len(wp) - max(0, -l)]) for l in lags]
    i = int(np.argmax(np.abs(cc)))
    print(f'  corr(x, pitch) at lags -3..+3 s: largest {cc[i]:+.3f} at {lags[i] * 0.1:+.1f} s (positive = pitch later than x)')
    print(f'  corr(yaw wander, pitch wander) {corr(wyaw, wp):+.3f}, corr(yaw wander, roll wander) {corr(wyaw, wr):+.3f}')
    win = (ti >= a) & (ti <= b)
    dti = np.median(np.diff(ti))
    white_a = np.diff(acc[win, 0]).std() / math.sqrt(2)
    print(f'  accelerometer x: raw std {acc[win, 0].std():.4f} m/s^2, sample-to-sample noise {white_a:.4f}; white noise through the {tau} s low-pass gives pitch std {math.degrees(white_a * math.sqrt(dti / (2 * tau)) / 9.81):.4f} deg (raw low-passed pitch measured {math.degrees(pitch[win].std()):.4f} deg)')
    f, pk, sh = spectrum(tl, np.interp(tl, ti, pitch))
    print(f'  spectrum of the pitch: largest bin {f:.3f} Hz, below 0.1 Hz {100 * sh[0]:.0f} %, 0.1-1 Hz {100 * sh[1]:.0f} %, 1-5 Hz {100 * sh[2]:.0f} %')
    print('-- H1 / H2 evidence:')
    for c in ('fitness', 'inlier_ratio', 'num_inliers', 'num_source'):
        v = np.array([float(getattr(m, c)) for _, m in lp])
        print(f'  corr(x wander, {c} 1 s MA) {corr(wx, w(v)):+.3f}, y {corr(wy, w(v)):+.3f}; {c} mean {v.mean():.4g} std {v.std():.3g}')
    js = [(t, m) for t, m in d['/j100_0948/platform/joint_states'] if a <= t <= b]
    wv = np.array([np.mean(m.velocity) * WHEEL_R for _, m in js])
    print(f'  wheels: max |v| {1e3 * np.abs(wv).max():.2f} mm/s, net from positions {1e3 * WHEEL_R * (np.mean(js[-1][1].position) - np.mean(js[0][1].position)):+.2f} mm')
    ax_win = acc[(ti >= a) & (ti <= b), 0]
    print(f'  IMU acc x std {ax_win.std():.3f} m/s^2; a 2 mm wander at 0.05 Hz needs only {1e3 * 2e-3 * (2 * math.pi * 0.05) ** 2:.3f} mm/s^2, so the IMU cannot see or exclude it')
    if figure:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
        tr = lambda t: np.asarray(t) - a
        ax[0].plot(tr(tl), 1e3 * (xl - SP), lw=0.5, color='0.65', label='lidar x'); ax[0].plot(tr(te), 1e3 * (xe - SP), lw=0.7, color='C0', label='estimate x')
        ax[0].plot(tr(tl[nl - 1:]), 1e3 * (ma(xl, nl) - SP), lw=1.3, color='k', label='lidar x, 1 s MA'); ax[0].set_ylabel('x - x0 [mm]'); ax[0].legend(fontsize=8, ncol=3, loc='upper right')
        ax[1].plot(tr(tl), 1e3 * yl, lw=0.5, color='0.65', label='lidar y'); ax[1].plot(tr(te), 1e3 * ye, lw=0.7, color='C1', label='estimate y')
        ax[1].plot(tr(tl[nl - 1:]), 1e3 * ma(yl, nl), lw=1.3, color='k', label='lidar y, 1 s MA'); ax[1].set_ylabel('y [mm]'); ax[1].legend(fontsize=8, ncol=3, loc='upper right')
        ax[2].plot(tr(te), 1e3 * vb, lw=0.5, color='C2'); ax[2].set_ylabel('v_b_hat [mm/s]')
        ax[3].plot(tr([t for t, _ in js]), 1e3 * wv, lw=0.6, color='C3'); ax[3].set_ylabel('wheel speed [mm/s]'); ax[3].set_xlabel('s from the start of the gate window')
        fig.suptitle(f'{label} ({name}): robot e-stop {set(m.data for _, m in d["/j100_0948/platform/emergency_stop"])}, belt stopped')
        fig.tight_layout()
        fig.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'figures', f'diagnose_{label.lower()}.png'), dpi=100)
        plt.close(fig)
    return np.median([m.covariance[0] for _, m in lp]), vb.std(), est[-1][1].belt_speed_variance, (wx, wy, wp, wr)


def diagnose_all():
    cfg = ekf_config()
    print('-- f. estimator_robot.yaml has no noise override; estimator.yaml, treadmill_ekf:')
    print({k: cfg.get(k, 'code default 0.01') for k in ('rate', 'sigma_wheel', 'sigma_vb_walk', 'position_walk', 'meas_sigma_floor_xy', 'lidar_time_offset')})
    rows = [(l, diagnose(n, l, cfg, l != 'G1b')) for n, l in (('run_20261028_133125_g0', 'G0'), ('run_20261028_133425_g1', 'G1'), ('run_20261028_133722_g1b', 'G1b'))]
    print('\n-- f. steady state of the x / v_b channel with those values (robot still, 10 Hz updates):')
    for l, (cov_x, vb_std, vb_var, _) in rows:
        r_var = cov_x + cfg['meas_sigma_floor_xy'] ** 2
        s, K, gx, gv = steady_state(cfg, r_var)
        print(f'  {l}: lidar covariance x median {1e3 * math.sqrt(cov_x):.2f} mm std + floor {1e3 * cfg["meas_sigma_floor_xy"]:.1f} mm -> R {1e3 * math.sqrt(r_var):.2f} mm std; gains K_x {K[0]:.3f}, K_vb {K[1]:.3f} 1/s; '
              f'filter-believed std v_b {1e3 * s:.1f} mm/s (bag {1e3 * math.sqrt(vb_var):.1f}); '
              f'per mm of white lidar noise: x_hat {gx:.2f} mm, v_b_hat {gv:.2f} mm/s; measured v_b_hat std {1e3 * vb_std:.2f} mm/s')


    print('\n-- e. levelling, out of sample: slopes fitted on G0 only, applied to the other gates (1 s MA wander):')
    wx0, wy0, wp0, wr0 = rows[0][1][3]
    sx0, _ = fit_residual(wx0, wp0); sy0, _ = fit_residual(wy0, wr0)
    for l, r in rows[1:]:
        wx, wy, wp, wr = r[3]
        print(f'  {l}: x wander std {wx.std():.3f} -> {(wx - sx0 * wp).std():.3f} mm, corr(x, G0 slope x pitch) {corr(wx, sx0 * wp):+.3f}; y {wy.std():.3f} -> {(wy - sy0 * wr).std():.3f} mm, corr {corr(wy, sy0 * wr):+.3f}')


if __name__ == '__main__':
    if '--diagnose' in sys.argv:
        diagnose_all()
    else:
        g0()
        g1x('run_20261028_133425_g1')
        g1x('run_20261028_133722_g1b')
