#!/usr/bin/env python3
"""Refit of the EKF lidar_time_offset with the method of analysis/lab_20261028/estimate_lidar_offset.py (G2): lag of the lidar-derived
velocity (d/dt of /treadmill/lidar_pose x at its header stamp) behind the wheel speed (joint_states mean * 0.098), by cross-correlation,
lags -0.3 .. +0.1 s in 5 ms steps; offset = -lag. Same code path (velocity gradient, 5 ms grid, zero-mean normalised correlation).
Difference: the windows are not hand-picked but sliding (--win 20 s, step 5 s, from `--t0` bag-relative s); each window is kept if its correlation
is >= --min-corr. Independent of the EKF's own offset (raw header stamps).

    python3 refit_lidar_offset.py out.csv BAG[:t0:t1] ...        (needs ROS 2 environment: rosbag2_py, erdem_treadmill_msgs)
"""
import csv, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from erdem_treadmill_msgs.msg import LidarPose

NS = 'j100_0948'


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/treadmill/lidar_pose', f'/{NS}/platform/joint_states']))
    lp, js, T0 = [], [], None
    while r.has_next():
        tp, data, t = r.read_next()
        T0 = T0 or t * 1e-9
        if tp.endswith('lidar_pose'):
            m = deserialize_message(data, LidarPose)
            if m.valid: lp.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.x))
        else:
            m = deserialize_message(data, JointState)
            js.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.mean(m.velocity) * 0.098))
    return np.array(lp), np.array(js), T0


def window_fit(lp, js, t0, t1):
    k = (lp[:, 0] > t0) & (lp[:, 0] < t1)
    if k.sum() < 30: return None
    vg = np.gradient(lp[k, 1], lp[k, 0])
    tt = np.arange(t0 + 0.5, t1 - 0.5, 0.005)
    A = np.interp(tt, lp[k, 0], vg); A -= A.mean()
    best = (-1, 0)
    for L in np.arange(-0.3, 0.1, 0.005):
        B = np.interp(tt - L, js[:, 0], js[:, 1]); B -= B.mean()
        c = np.dot(A, B) / np.sqrt(np.dot(A, A) * np.dot(B, B) + 1e-30)
        best = max(best, (c, L))
    return best[0], -best[1], float(np.std(np.interp(tt, js[:, 0], js[:, 1])))


def main():
    out = sys.argv[1]; rows = []
    for spec in sys.argv[2:]:
        p = spec.split(':'); bag = p[0]
        lp, js, T0 = load(bag)
        a = float(p[1]) if len(p) > 1 else 0.0; b = float(p[2]) if len(p) > 2 else (js[-1, 0] - T0)
        t = a
        while t + 20 <= b:
            f = window_fit(lp, js, T0 + t, T0 + t + 20)
            if f: rows.append((os.path.basename(bag.rstrip('/')), t, t + 20, f[0], f[1], f[2]))
            t += 5
        print(bag, 'windows', sum(1 for r in rows if r[0] == os.path.basename(bag.rstrip('/'))), flush=True)
    with open(out, 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['bag', 't0', 't1', 'corr', 'offset_s', 'wheel_speed_std_ms']); w.writerows(rows)


if __name__ == '__main__':
    main()
