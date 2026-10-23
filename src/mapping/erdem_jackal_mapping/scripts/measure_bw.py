#!/usr/bin/env python3
"""Measure the bandwidth (serialized bytes) of the topics sent to the PC.

usage (on the robot, mapping running):  python3 measure_bw.py [seconds=30] [topic ...]
default topics: /erdem_map/map /erdem_map/scan /erdem_map/odom /erdem_map/path /tf
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
topics = sys.argv[2:] or ['/erdem_map/map', '/erdem_map/scan', '/erdem_map/odom', '/erdem_map/path', '/tf']
rclpy.init()
n = Node('measure_bw')
stat = {t: [0, 0] for t in topics}
for t in topics:
    info = n.get_topic_names_and_types()
    names = dict(info)
    typ = None
    end = time.time() + 5
    while t not in dict(n.get_topic_names_and_types()) and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.2)
    typ = dict(n.get_topic_names_and_types()).get(t, [None])[0]
    if typ is None:
        print(f'{t}: not found')
        continue
    from rosidl_runtime_py.utilities import get_message
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT if t == '/tf' else ReliabilityPolicy.RELIABLE)
    n.create_subscription(get_message(typ), t, lambda m, t=t: None, qos, raw=False)
    n.create_subscription(get_message(typ), t, lambda b, t=t: (stat[t].__setitem__(0, stat[t][0] + 1), stat[t].__setitem__(1, stat[t][1] + len(b))),
                          qos, raw=True)
t0 = time.time()
while time.time() - t0 < secs:
    rclpy.spin_once(n, timeout_sec=0.1)
el = time.time() - t0
tot = 0.0
print(f'{"topic":22s} {"msgs/s":>7s} {"kB/msg":>8s} {"kB/s":>8s}  (over {el:.0f} s)')
for t, (c, b) in stat.items():
    if c:
        print(f'{t:22s} {c / el:7.2f} {b / c / 1e3:8.1f} {b / el / 1e3:8.1f}')
        tot += b / el
print(f'{"TOTAL":22s} {"":>7s} {"":>8s} {tot / 1e3:8.1f} kB/s')
rclpy.shutdown()
