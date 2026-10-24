#!/usr/bin/env python3
"""Registration error vs displacement from the taught pose, robot passive (controller not running).
Teach at x0, then teleport the robot to x0 + d and read the ICP pose (lidar_pose) and the EKF estimate: error = estimate - ground truth.
usage: python3 displacement_scan.py   (sim up, x0 from the installed control.yaml)"""
import os
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from erdem_treadmill_msgs.msg import LidarPose, TreadmillEstimate

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', '..', 'stage3c'))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim.ground_truth import GroundTruth  # noqa: E402
from erdem_treadmill_sim.verify import ROBOT, set_pose  # noqa: E402

rclpy.init()
r = Recorder3c()
with open(os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config', 'control.yaml')) as f:
    r.x0 = float(yaml.safe_load(f)['controller_node']['ros__parameters']['setpoint']['x'])
lp, cost = [], []
r.create_subscription(LidarPose, '/treadmill/lidar_pose', lambda m: (lp.append((r.now(), m.x, m.y, m.yaw, float(m.valid))), cost.append((m.processing_ms, m.latency_ms, m.num_source, m.iterations))), 50)
gt = GroundTruth([ROBOT], keep=4000)
r.set_speed(0.0)
r.set_incline(0.0)
r.place(0.0)
r.wait_sim(2.0)
print('teach:', r.call(r.capture, timeout=130).message, f' x0 = {1e3 * r.x0:.1f} mm', flush=True)
r.call(r.ekf_reset)
r.wait_valid_estimate()
print('| d [mm] (ground truth - x0) | ICP x - GT [mm] | EKF x - GT [mm] | ICP y - GT y [mm] | ICP yaw [mrad] |', flush=True)
print('|---|---|---|---|---|', flush=True)
for d in (0.0, 0.01, 0.02, 0.04, -0.01, -0.02, -0.04, 0.0):
    set_pose(ROBOT, r.x0 + d, 0.0, 0.16 + (r.x0 + d + 0.7) * 0.0 + 0.09, 0.0, 0.0)
    r.wait_sim(1.5)
    t1 = r.now()
    r.wait_sim(1.0)
    L = np.array([q for q in lp if q[0] > t1 and q[4] > 0])
    g = gt.latest(ROBOT)
    e = r.est_msg
    print(f'| {1e3 * d:+.0f} ({1e3 * (g[1][0] - r.x0):+.1f}) | {1e3 * (L[:, 1].mean() - g[1][0]):+.1f} | {1e3 * (e.x - g[1][0]):+.1f} | {1e3 * (L[:, 2].mean() - g[1][1]):+.1f} | {1e3 * L[:, 3].mean():+.1f} |', flush=True)
c = np.array(cost)
print(f'cost: processing {c[:, 0].mean():.1f} ms (max {c[:, 0].max():.1f}), latency {c[:, 1].mean():.1f} ms, source points {c[:, 2].mean():.0f}, iterations {c[:, 3].mean():.1f}', flush=True)
os._exit(0)
