"""ROS 2 front end of the simulated treadmill.

  /treadmill/cmd_speed    std_msgs/Float64  belt speed magnitude [m/s]
  /treadmill/cmd_incline  std_msgs/Float64  incline [%]
  /treadmill/state        TreadmillState    ramped speed / incline, 20 Hz

Real-machine constraints enforced here: the belt is either stopped or runs at
>= speed.min_kmh; speed and incline change at limited rates. The ramped values are
sent to Gazebo on /treadmill/gz/belt_speed and /treadmill/gz/incline_joint
(bridged by the launch file to the TrackController and the joint controller).
The belt surface always moves toward the rear (-x of the treadmill frame).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64

from erdem_treadmill_description.treadmill_model import BELT_GZ_SIGN, load_params
from erdem_treadmill_msgs.msg import TreadmillState
from erdem_treadmill_sim.belt_limits import below_minimum, min_speed_ms


def move_toward(current, target, max_step):
    if abs(target - current) <= max_step:
        return target
    return current + math.copysign(max_step, target - current)


class TreadmillInterface(Node):

    def __init__(self):
        super().__init__('treadmill_interface')
        default_yaml = os.path.join(
            get_package_share_directory('erdem_treadmill_description'),
            'config', 'treadmill.yaml')
        path = self.declare_parameter('treadmill_yaml', default_yaml).value
        p = load_params(path)
        self.v_min = min_speed_ms(p['speed']['min_kmh'])
        self.v_max = p['speed']['max']
        # belt ramp [m/s^2], both ways: treadmill.yaml speed.ramp unless the parameter belt_ramp (> 0) overrides it
        ramp = self.declare_parameter('belt_ramp', -1.0).value
        self.accel = ramp if ramp > 0 else p['speed']['ramp']
        self.inc_min = p['incline']['min_percent']
        self.inc_max = p['incline']['max_percent']
        self.inc_rate = p['incline']['ramp']
        self.rate_hz = self.declare_parameter('control_rate', 50.0).value
        self.state_hz = self.declare_parameter('state_rate', 20.0).value

        self.speed_target = 0.0
        self.speed = 0.0
        self.incline_target = 0.0
        self.incline = 0.0
        self.last_t = None
        self.estop = False

        self.create_subscription(Float64, '/treadmill/cmd_speed', self.on_speed, 10)
        self.create_subscription(Float64, '/treadmill/cmd_incline', self.on_incline, 10)
        self.create_subscription(
            Bool, '/treadmill/estop_request', self.on_estop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.pub_belt = self.create_publisher(Float64, '/treadmill/gz/belt_speed', 10)
        self.pub_incline = self.create_publisher(Float64, '/treadmill/gz/incline_joint', 10)
        self.pub_state = self.create_publisher(TreadmillState, '/treadmill/state', 10)
        self.create_timer(1.0 / self.rate_hz, self.step)
        self.create_timer(1.0 / self.state_hz, self.publish_state)
        self.get_logger().info(
            f'speed: 0 or {self.v_min:.4f}..{self.v_max} m/s @ {self.accel} m/s^2, '
            f'incline: {self.inc_min}..{self.inc_max} % @ {self.inc_rate} %/s')

    def on_estop(self, msg):
        if msg.data and not self.estop:
            self.estop = True
            self.speed_target = 0.0
            self.get_logger().error('ESTOP request: stopping the belt (normal ramp), speed commands ignored')
        elif not msg.data and self.estop:
            self.estop = False
            self.get_logger().info('estop released')

    def on_speed(self, msg):
        v = msg.data
        if self.estop:
            self.get_logger().warn(f'cmd_speed {v:.2f} ignored: estop active', throttle_duration_sec=2.0)
            return
        if not math.isfinite(v) or v < 0.0:
            self.get_logger().warn(f'cmd_speed {v} rejected: must be a finite magnitude >= 0')
        elif v == 0.0:
            self.speed_target = 0.0
        elif below_minimum(v, self.v_min):
            self.get_logger().warn(
                f'cmd_speed {v:.3f} rejected: belt is stopped or >= {self.v_min:.4f} m/s; '
                f'keeping target {self.speed_target:.3f}')
        else:
            if v > self.v_max:
                self.get_logger().warn(f'cmd_speed {v:.2f} clamped to {self.v_max} m/s')
            self.speed_target = min(v, self.v_max)

    def on_incline(self, msg):
        v = msg.data
        if not math.isfinite(v):
            self.get_logger().warn(f'cmd_incline {v} rejected: not finite')
            return
        clamped = min(max(v, self.inc_min), self.inc_max)
        if clamped != v:
            self.get_logger().warn(f'cmd_incline {v:.2f} clamped to {clamped:.2f} %')
        self.incline_target = clamped

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_t is None else now - self.last_t
        self.last_t = now
        if dt < 0.0 or dt > 1.0:      # sim reset or stall: do not jump
            dt = 0.0
        self.speed = move_toward(self.speed, self.speed_target, self.accel * dt)
        self.incline = move_toward(self.incline, self.incline_target, self.inc_rate * dt)
        # gz side: the model's TrackController moves the surface toward +x for positive
        # commands, rearward needs the negated speed; incline joint in rad, + = front rises
        self.pub_belt.publish(Float64(data=BELT_GZ_SIGN * self.speed))
        self.pub_incline.publish(Float64(data=math.atan(self.incline / 100.0)))

    def publish_state(self):
        m = TreadmillState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.speed_target = self.speed_target
        m.speed = self.speed
        m.incline_target = self.incline_target
        m.incline = self.incline
        m.incline_angle_deg = math.degrees(math.atan(self.incline / 100.0))
        self.pub_state.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = TreadmillInterface()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
