"""Live per-scan estimator latency on the robot: /treadmill/lidar_pose -> CSV + a summary line every 10 s.

Each line also says whether the ZED driver is up (a publisher on its IMU topic), so the latency with and without the ZED can
be compared in one session.  Started by estimator_robot.launch.py (latency_log:=true, live mode).
CSV: ~/erdem_jackal_data/estimator/latency_<time>.csv (wall time, scan stamp, latency_ms, processing_ms, source points, valid, zed).
"""
import datetime
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node

from erdem_treadmill_msgs.msg import LidarPose


class LatencyMonitor(Node):
    def __init__(self):
        super().__init__('latency_monitor')
        ns = self.declare_parameter('robot_ns', 'j100_0948').value
        self.period = self.declare_parameter('summary_period', 10.0).value
        self.zed_topic = self.declare_parameter('zed_topic', f'/{ns}/sensors/camera_0/imu/data').value
        out = os.path.expanduser(self.declare_parameter('out_dir', '~/erdem_jackal_data/estimator').value)
        os.makedirs(out, exist_ok=True)
        self.path = os.path.join(out, f'latency_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv')
        self.csv = open(self.path, 'w', buffering=1)
        self.csv.write('wall_time,stamp,latency_ms,processing_ms,num_source,valid,zed_up\n')
        self.win = []
        self.zed = self.zed_up()
        self.create_subscription(LidarPose, '/treadmill/lidar_pose', self.on_pose, 10)
        self.create_timer(self.period, self.summary)
        self.get_logger().info(f'logging per-scan latency to {self.path}')

    def zed_up(self):
        return self.count_publishers(self.zed_topic) > 0

    def on_pose(self, m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.csv.write(f'{time.time():.3f},{stamp:.3f},{m.latency_ms:.2f},{m.processing_ms:.2f},{m.num_source},'
                       f'{int(m.valid)},{int(self.zed)}\n')
        self.win.append((m.latency_ms, m.processing_ms, m.valid))

    def summary(self):
        self.zed = self.zed_up()
        if not self.win:
            self.get_logger().warn(f'no /treadmill/lidar_pose in the last {self.period:.0f} s (ZED {"up" if self.zed else "down"})')
            return
        lat = np.array([w[0] for w in self.win])
        reg = np.array([w[1] for w in self.win])
        valid = 100.0 * np.mean([w[2] for w in self.win])
        line = (f'{len(lat) / self.period:4.1f} Hz | latency mean {lat.mean():5.1f} p95 {np.percentile(lat, 95):5.1f} '
                f'max {lat.max():5.1f} ms | registration p95 {np.percentile(reg, 95):5.1f} ms | valid {valid:3.0f} % | '
                f'ZED {"up" if self.zed else "down"}')
        # one call site per severity: rclpy raises "Logger severity cannot be changed between calls" if a single call site
        # logs with both (it did when p95 crossed 50 ms, 11 Nov smoke_pid)
        if np.percentile(lat, 95) >= 50.0:
            self.get_logger().warn(line)
        else:
            self.get_logger().info(line)
        self.win = []


def main():
    rclpy.init()
    n = LatencyMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.csv.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
