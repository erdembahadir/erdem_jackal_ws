#!/usr/bin/env python3
"""Readiness probe of one sim instance (domain from the environment): /clock advancing in ROS and lidar scans arriving.
usage: sim_ready.py [timeout_s=40]   exit 0 = ready, 1 = not ready (prints what is missing).  Ready = the clock advanced >= 2 s of sim time and >= 3 scans arrived."""
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2

timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
rclpy.init()
n = Node('sim_ready_probe')
clock, scans = [], [0]
n.create_subscription(Clock, '/clock', lambda m: clock.append(m.clock.sec + m.clock.nanosec * 1e-9), 10)
n.create_subscription(PointCloud2, '/j100_0000/sensors/lidar3d_0/points', lambda m: scans.__setitem__(0, scans[0] + 1),
                      QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
t0 = time.time()
ok = False
while time.time() - t0 < timeout:
    rclpy.spin_once(n, timeout_sec=0.2)
    if len(clock) > 10 and clock[-1] - clock[0] >= 2.0 and scans[0] >= 3:
        ok = True
        break
if not ok:
    print(f'not ready after {timeout:.0f} s: /clock messages {len(clock)}'
          + (f' (advanced {clock[-1] - clock[0]:.1f} s)' if clock else ' (none: ROS clock bridge not connected to Gazebo)') + f', scans {scans[0]}', flush=True)
os._exit(0 if ok else 1)
