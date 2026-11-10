#!/usr/bin/env python3
"""Live message age on the robot (read-only: subscribes only, publishes nothing): receive time - header stamp per topic, the
stamp interval and its jitter.  Raw subscriptions (the header stamp is read from bytes 4..12 of the CDR payload), so the XT32
clouds are never deserialized.  Run in the robot's normal ROS environment (no sim_mode), robot standing still.

  python3 ~/erdem_jackal_ws/analysis/timing_fix/age_probe.py [--seconds 15] [--topics ...]

Reading the result:
  device time stamps   -> stamp intervals regular (std << receive-interval std), age = transport delay (can be large)
  host receive stamps  -> stamp-interval std ~ receive-interval std, age small and positive
  lidar (header = first packet of the 100 ms frame): age ~0.10-0.11 s in receive-time mode and with a working PTP lock;
  a negative age, or one near 37 s, is a clock error (PTP UTC/TAI offset, see PTP_PLAN.md).
"""
import argparse
import struct
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

NS = '/j100_0948'
DEFAULT = [f'{NS}/sensors/lidar3d_0/points', f'{NS}/platform/joint_states', f'{NS}/sensors/imu_0/data',
           f'{NS}/platform/bms/state', f'{NS}/platform/odom', '/treadmill/lidar_pose', '/treadmill/estimate']


def cdr_stamp(buf):
    """header.stamp of a serialized message whose first field is std_msgs/Header (4-byte CDR encapsulation, then int32 sec,
    uint32 nanosec)."""
    sec, nsec = struct.unpack_from('<iI', buf, 4)
    return sec + nsec * 1e-9


class Probe(Node):
    def __init__(self, topics):
        super().__init__('erdem_age_probe')
        self.data = {}
        deadline = time.time() + 5.0
        found = {}
        while time.time() < deadline and len(found) < len(topics):
            found = {n: t[0] for n, t in self.get_topic_names_and_types() if n in topics}
            time.sleep(0.2)
        for name in topics:
            if name not in found:
                print(f'  {name}: not published')
                continue
            cls = get_message(found[name])
            if 'header' not in cls.get_fields_and_field_types() or list(cls.get_fields_and_field_types())[0] != 'header':
                print(f'  {name}: no header, skipped')
                continue
            self.data[name] = []
            self.create_subscription(cls, name, lambda b, n=name: self.data[n].append((time.time(), cdr_stamp(b))),
                                     qos_profile_sensor_data, raw=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=15.0)
    ap.add_argument('--topics', nargs='+', default=DEFAULT)
    a = ap.parse_args()
    rclpy.init()
    p = Probe(a.topics)
    end = time.time() + a.seconds
    while time.time() < end:
        rclpy.spin_once(p, timeout_sec=0.05)
    print(f'message age (receive wall time - header stamp), {a.seconds:.0f} s:')
    for n, rows in p.data.items():
        if len(rows) < 3:
            print(f'  {n}: {len(rows)} messages')
            continue
        r = np.array(rows)
        age = (r[:, 0] - r[:, 1]) * 1e3
        si, ri = np.diff(r[:, 1]) * 1e3, np.diff(r[:, 0]) * 1e3
        print(f'  {n}: n {len(r)}, age median {np.median(age):.1f} ms (min {age.min():.1f}, p95 {np.percentile(age, 95):.1f}, '
              f'max {age.max():.1f}); stamp interval {np.median(si):.2f} ms std {si.std():.2f}; receive interval std {ri.std():.2f}')
    p.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
