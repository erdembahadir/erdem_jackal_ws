#!/usr/bin/env python3
"""Scan-timing probe: gz-side, bridge-side and localizer-side stamps vs wall time, RTF and CPU load.

usage: python3 probe_lidar.py DURATION_S OUT.json
Run while the sim is up (headless, estimator + control).  Stages:
  gz     raw gz-transport PointCloudPacked   (sim stamp, wall arrival)
  ros    bridged sensor_msgs/PointCloud2     (header stamp, wall arrival)
  pose   /treadmill/lidar_pose               (header stamp = scan stamp, wall arrival)
"""
import json
import sys
import threading
import time

import psutil
import rclpy
from rclpy.node import Node
import os
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
CLOUD_QOS = (QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE) if os.environ.get('PROBE_RELIABLE') else qos_profile_sensor_data)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from erdem_treadmill_msgs.msg import LidarPose

dur = float(sys.argv[1])
out = sys.argv[2]
rec = {'gz': [], 'ros': [], 'pose': [], 'clock': []}
lock = threading.Lock()

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
    gzn = GzNode()

    def on_gz(msg):
        with lock:
            rec['gz'].append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, time.monotonic()))
    gzn.subscribe(PointCloudPacked, '/j100_0000/sensors/lidar3d_0/scan/points', on_gz)
except Exception as e:  # noqa: BLE001
    print('gz stage unavailable:', e)


class P(Node):
    def __init__(self):
        super().__init__('probe_lidar', parameter_overrides=[])
        self.create_subscription(PointCloud2, '/j100_0000/sensors/lidar3d_0/points', self.cb_ros, CLOUD_QOS)
        self.create_subscription(LidarPose, '/treadmill/lidar_pose', self.cb_pose, 10)
        self.create_subscription(Clock, '/clock', self.cb_clock, 10)

    def cb_ros(self, m):
        with lock:
            rec['ros'].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.monotonic()))

    def cb_pose(self, m):
        with lock:
            rec['pose'].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.monotonic(), bool(getattr(m, 'valid', True)), float(m.processing_ms), float(m.latency_ms)))

    def cb_clock(self, m):
        with lock:
            rec['clock'].append((m.clock.sec + m.clock.nanosec * 1e-9, time.monotonic()))


rclpy.init()
n = P()
procs = {p.pid: p for p in psutil.process_iter(['name', 'cmdline']) if 'gz' in (p.info['name'] or '') or 'ruby' in (p.info['name'] or '')}
for p in procs.values():
    p.cpu_percent(None)
cpu = []
t0 = time.monotonic()
while time.monotonic() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.1)
    if int((time.monotonic() - t0) * 10) % 20 == 0:
        cpu.append(sum(p.cpu_percent(None) for p in procs.values() if p.is_running()) / 100.0)
        time.sleep(0.11)
rec['cpu_cores_gz'] = cpu
rec['load'] = psutil.getloadavg()
json.dump(rec, open(out, 'w'))
print('saved', out, {k: len(v) for k, v in rec.items() if isinstance(v, list)})
