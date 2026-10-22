"""TEST-ONLY oracle: publishes the Gazebo ground truth in the TreadmillEstimate format (pose, and the true belt
speed from /treadmill/state) on /treadmill/oracle_estimate. Used by the Stage 3 evaluation to run a controller
on perfect information and separate estimation error from control error. Never used by a real controller."""
import math

import rclpy
from rclpy.node import Node

from erdem_treadmill_msgs.msg import TreadmillEstimate, TreadmillState
from erdem_treadmill_sim.ground_truth import GroundTruth


class OracleEstimate(Node):

    def __init__(self):
        super().__init__('oracle_estimate')
        self.entity = self.declare_parameter('robot_entity', 'j100_0000/robot').value
        self.gt = GroundTruth([self.entity])
        self.belt = 0.0
        self.create_subscription(TreadmillState, '/treadmill/state', lambda m: setattr(self, 'belt', m.speed), 10)
        self.pub = self.create_publisher(TreadmillEstimate, '/treadmill/oracle_estimate', 10)
        self.create_timer(0.01, self.step)

    def step(self):
        g = self.gt.latest(self.entity)
        if g is None:
            return
        w, x, y, z = g[2]
        m = TreadmillEstimate()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'treadmill'
        m.x, m.y = float(g[1][0]), float(g[1][1])
        m.yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        m.belt_speed = float(self.belt)
        m.valid = True
        m.lidar_age = 0.0
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = OracleEstimate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
