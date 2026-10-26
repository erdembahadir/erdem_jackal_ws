"""Startup check of the simulated lidar: reports clearly when no scan arrives within `timeout` s (wall time) after
the simulation clock starts, and once when the first scan arrives.  Unsubscribes after the first scan (no 2 MB
clouds to this process afterwards)."""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2


class LidarWatchdog(Node):
    def __init__(self):
        super().__init__('lidar_watchdog')
        self.topic = self.declare_parameter('topic', '/j100_0000/sensors/lidar3d_0/points').value
        self.timeout = float(self.declare_parameter('timeout', 15.0).value)
        self.t_clock = None              # wall time of the first /clock message (Gazebo running)
        self.warned = 0
        self.sub_clock = self.create_subscription(Clock, '/clock', self.on_clock, 1)
        self.sub = self.create_subscription(PointCloud2, self.topic, self.on_scan, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0, self.tick)

    def on_clock(self, _m):
        self.t_clock = time.monotonic()
        self.destroy_subscription(self.sub_clock)
        self.sub_clock = None

    def on_scan(self, m):
        if self.sub is None:
            return
        dt = 0.0 if self.t_clock is None else time.monotonic() - self.t_clock
        self.get_logger().info(f'lidar OK: first scan on {self.topic} {dt:.1f} s after the sim clock started '
                               f'({m.width * m.height} points)')
        self.destroy_subscription(self.sub)
        self.sub = None
        self.timer.cancel()

    def tick(self):
        if self.sub is None or self.t_clock is None:
            return
        waited = time.monotonic() - self.t_clock
        if waited >= self.timeout * (self.warned + 1):
            self.warned += 1
            pubs = self.count_publishers(self.topic)
            self.get_logger().error(
                f'NO LIDAR SCANS on {self.topic} {waited:.0f} s after the sim clock started (publishers: {pubs}). '
                'The estimator cannot work. Stop this launch (Ctrl-C), run "ros2 run erdem_treadmill_sim sim_kill" '
                '(it lists leftovers), then start again.')


def main():
    rclpy.init()
    node = LidarWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
