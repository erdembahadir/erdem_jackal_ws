"""Adds gaussian noise to the wheel speeds of the simulated platform (Gazebo's ros2_control does not).

/<ns>/platform/joint_states -> /<ns>/platform/joint_states_noisy, noise on `velocity` of the wheel joints
with std `velocity_stddev` [m/s] converted with the wheel radius. The estimator reads the noisy topic in
sim; on the real robot it reads platform/joint_states.
"""
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class SimWheelNoise(Node):

    def __init__(self):
        super().__init__('sim_wheel_noise')
        ns = self.declare_parameter('robot_ns', 'j100_0000').value
        self.sigma = self.declare_parameter('velocity_stddev', 0.01).value
        self.radius = self.declare_parameter('wheel_radius', 0.098).value
        self.pub = self.create_publisher(JointState, f'/{ns}/platform/joint_states_noisy', 10)
        self.create_subscription(JointState, f'/{ns}/platform/joint_states', self.on_msg, 10)

    def on_msg(self, msg):
        out = JointState()
        out.header = msg.header
        out.name = list(msg.name)
        out.position = list(msg.position)
        out.effort = list(msg.effort)
        sig = self.sigma / self.radius
        out.velocity = [v + random.gauss(0.0, sig) if 'wheel' in n else v
                        for n, v in zip(msg.name, msg.velocity)]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimWheelNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
