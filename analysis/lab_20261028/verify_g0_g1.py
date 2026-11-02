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
"""
import collections
import math
import os

import numpy as np
import rosbag2_py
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


if __name__ == '__main__':
    g0()
    g1x('run_20261028_133425_g1')
    g1x('run_20261028_133722_g1b')
