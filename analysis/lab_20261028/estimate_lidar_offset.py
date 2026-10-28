"""Lidar-to-wheel time offset from a bag with the robot moving: lag of the lidar-derived ground velocity (dx/dt of
/treadmill/lidar_pose at its header stamp) behind the wheel speed (joint_states), by cross-correlation per window.
The result is the EKF parameter lidar_time_offset (the time on the wheel / IMU time line that a pose stamped t describes is
t + offset).

  python3 estimate_lidar_offset.py <bag> --windows 100:124 131:141 179:183.5     (bag-relative seconds)
"""
import argparse
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

from erdem_treadmill_msgs.msg import LidarPose

ap = argparse.ArgumentParser()
ap.add_argument('bag', nargs='?', default='~/erdem_jackal_data/bags/run_20261028_134254_g2')
ap.add_argument('--windows', nargs='+', default=['100:124', '131:141', '156:161', '179:183.5'])
ap.add_argument('--ns', default='j100_0948')
a = ap.parse_args()
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(a.bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/treadmill/lidar_pose', f'/{a.ns}/platform/joint_states']))
lp, js, T0 = [], [], None
while r.has_next():
    tp, data, t = r.read_next()
    T0 = T0 or t * 1e-9
    if tp.endswith('lidar_pose'):
        m = deserialize_message(data, LidarPose)
        if m.valid:
            lp.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.x))
    else:
        m = deserialize_message(data, JointState)
        js.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.mean(m.velocity) * 0.098))
lp, js = np.array(lp), np.array(js)
res = []
for w in a.windows:
    t0, t1 = (T0 + float(v) for v in w.split(':'))
    k = (lp[:, 0] > t0) & (lp[:, 0] < t1)
    vg = np.gradient(lp[k, 1], lp[k, 0])
    tt = np.arange(t0 + 0.5, t1 - 0.5, 0.005)
    A = np.interp(tt, lp[k, 0], vg); A -= A.mean()
    best = (-1, 0)
    for L in np.arange(-0.3, 0.1, 0.005):          # wheel speed at t - L vs lidar velocity at stamp t; offsets -0.1..+0.3 s (the
                                                   # oscillation period, 0.6 s, would alias a wider search)
        B = np.interp(tt - L, js[:, 0], js[:, 1]); B -= B.mean()
        c = np.dot(A, B) / np.sqrt(np.dot(A, A) * np.dot(B, B))
        best = max(best, (c, L))
    # the lidar velocity at stamp t matches the wheel speed at t - L, i.e. the pose stamped t describes wheel time t + offset with
    # offset = -L if L < 0 (lidar leads)
    res.append(-best[1])
    print(f'window {w} s: correlation {best[0]:.2f}, lidar_time_offset {-best[1]:+.3f} s')
print(f'lidar_time_offset = {np.median(res):+.3f} s (median of {len(res)} windows, spread {np.ptp(res):.3f} s)')
