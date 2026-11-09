#!/usr/bin/env python3
"""Actuator lag (platform/cmd_vel -> wheel speed, first order + dead time) per recorded run, against the battery voltage
(read-only on the bags in ~/erdem_jackal_data/bags).  Same fit for every run: the wheel speed (mean of the 4 joint velocities x
0.098 m) is compared with K * lag(tau) * delay(T) of the commanded speed on a 5 ms grid; grid search over T 0-0.25 s (5 ms) and
tau 0.01-0.40 s, K by least squares; fit % = 100 (1 - |e| / |y - mean y|) as MATLAB's compare.  Windows: whole bag where
the command changes (sysid steps), or the engaged run (belt runs).  Times: bag receive times of both topics (same clock).

    python3 analysis/actuator_battery/battery_lag.py run_20261028_154011_g2c sysid_linear_steps_20261026_161009 ...
"""
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

NS = '/j100_0948'
R = 0.098


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [f'{NS}/platform/cmd_vel', f'{NS}/platform/joint_states', f'{NS}/platform/bms/state']
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
    out = {w: [] for w in want}
    while r.has_next():
        tp, data, t = r.read_next()
        m = deserialize_message(data, get_message(types[tp]))
        if tp.endswith('cmd_vel'):
            out[tp].append((t * 1e-9, m.twist.linear.x))
        elif tp.endswith('joint_states'):
            out[tp].append((t * 1e-9, R * float(np.mean(m.velocity)) if len(m.velocity) else np.nan))
        else:
            out[tp].append((t * 1e-9, m.voltage))
    return {k: np.array(v) for k, v in out.items()}


def fit(tc, uc, tw, yw, dt=0.005):
    t = np.arange(max(tc[0], tw[0]) + 0.3, min(tc[-1], tw[-1]), dt)
    u = np.interp(t, tc, uc, left=np.nan)
    idx = np.searchsorted(tc, t, side='right') - 1                      # zero-order hold of the command
    u = uc[np.clip(idx, 0, len(uc) - 1)]
    y = np.interp(t, tw, yw)
    best = None
    for T in np.arange(0.0, 0.2501, 0.005):
        n = int(round(T / dt))
        ud = np.concatenate([np.full(n, u[0]), u[:len(u) - n]])
        for tau in np.arange(0.01, 0.4001, 0.005):
            a = dt / (tau + dt)
            x = np.empty_like(ud); acc = ud[0]
            for i, v in enumerate(ud):
                acc += a * (v - acc); x[i] = acc
            K = float(np.dot(x, y) / max(np.dot(x, x), 1e-12))
            e = y - K * x
            f = 100 * (1 - np.linalg.norm(e) / max(np.linalg.norm(y - y.mean()), 1e-12))
            if best is None or f > best[3]:
                best = (K, tau, T, f)
    return best


def main(names):
    rows = []
    for nm in names:
        p = nm if os.path.isdir(nm) else os.path.expanduser(os.path.join('~/erdem_jackal_data/bags', nm))
        d = read(p)
        c, j, b = d[f'{NS}/platform/cmd_vel'], d[f'{NS}/platform/joint_states'], d[f'{NS}/platform/bms/state']
        if len(c) < 50 or len(j) < 50:
            print(f'{nm}: too few commands / joint states'); continue
        moving = np.flatnonzero(np.abs(c[:, 1]) > 1e-3)
        t0, t1 = c[moving[0], 0] - 1.0, c[moving[-1], 0] + 1.0
        kc = (c[:, 0] >= t0) & (c[:, 0] <= t1); kj = (j[:, 0] >= t0) & (j[:, 0] <= t1) & np.isfinite(j[:, 1])
        K, tau, T, f = fit(c[kc, 0], c[kc, 1], j[kj, 0], j[kj, 1])
        V = float(np.median(b[:, 1])) if len(b) else float('nan')
        rows.append((nm, V, K, tau, T, tau + T, f, t1 - t0))
        print(f'{nm:45s} battery {V:5.2f} V | K {K:.3f} tau {tau:.3f} s T {T:.3f} s (tau+T {tau + T:.3f}) | fit {f:.1f} % over {t1 - t0:.0f} s', flush=True)
    return rows


if __name__ == '__main__':
    main(sys.argv[1:])
