#!/usr/bin/env python3
"""Raw lidar registration pose vs EKF estimate vs ground truth, robot passive at the taught pose (controller not running).
usage: python3 lidar_vs_ekf.py [seconds=6]  -> mean / std of x, y, yaw in mm / mrad"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from erdem_treadmill_msgs.msg import LidarPose, TreadmillEstimate
from erdem_treadmill_sim.ground_truth import GroundTruth

rclpy.init()
n = Node('lidar_vs_ekf', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
lp, es = [], []
n.create_subscription(LidarPose, '/treadmill/lidar_pose', lambda m: lp.append((m.x, m.y, m.yaw, float(m.valid))), 50)
n.create_subscription(TreadmillEstimate, '/treadmill/estimate', lambda m: es.append((m.x, m.y, m.yaw)), 50)
gt = GroundTruth(['j100_0000/robot'])
import threading
threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
time.sleep(float(sys.argv[1]) if len(sys.argv) > 1 else 6)
g = gt.latest('j100_0000/robot')
L, E = np.array(lp), np.array(es)
L = L[L[:, 3] > 0]
w, x, y, z = g[2]
yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
print(f'ground truth      x {1e3 * g[1][0]:8.2f} y {1e3 * g[1][1]:7.2f} yaw {1e3 * yaw:7.2f}')
for name, a in (('lidar_pose (ICP)', L), ('EKF estimate', E)):
    print(f'{name:17s} x {1e3 * a[:, 0].mean():8.2f} y {1e3 * a[:, 1].mean():7.2f} yaw {1e3 * a[:, 2].mean():7.2f}   std x {1e3 * a[:, 0].std():.2f} y {1e3 * a[:, 1].std():.2f}  n {len(a)}')
import os
os._exit(0)
