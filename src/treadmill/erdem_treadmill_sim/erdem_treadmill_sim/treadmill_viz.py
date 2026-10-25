"""RViz view of the treadmill and the lab front wall, from the same treadmill.yaml as the sim.

Why markers and not a URDF + robot_state_publisher: the model is a list of boxes and cylinders that
erdem_treadmill_description already builds for the SDF (build_geometry / build_wall_parts), so the RViz
view is guaranteed to match the sim and needs no second generator; the only moving part is the incline,
which is one TF (treadmill -> treadmill_deck, rotation about the rear roller). The belt, the wall and the
glass are marker colours.

  /treadmill/markers   MarkerArray in frame 'treadmill' / 'treadmill_deck' (+ belt speed / incline text)
  TF treadmill -> treadmill_deck   from the measured incline joint (/treadmill/joint_states)
Run with /tf remapped to the robot namespace (the launch file does).
"""
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from erdem_treadmill_description.treadmill_model import (
    build_geometry, build_wall_parts, INCLINE_AXIS, load_params)
from erdem_treadmill_msgs.msg import TreadmillEstimate, TreadmillState
from erdem_treadmill_sim.ground_truth import rot_to_quat, rpy_to_rot

BELT_COLOR = (0.95, 0.55, 0.1, 1.0)
WALL_ALPHA = 0.85


class TreadmillViz(Node):

    def __init__(self):
        super().__init__('treadmill_viz')
        default_yaml = os.path.join(get_package_share_directory('erdem_treadmill_description'),
                                    'config', 'treadmill.yaml')
        p = load_params(self.declare_parameter('treadmill_yaml', default_yaml).value)
        self.treadmill = self.declare_parameter('treadmill_frame', 'treadmill').value
        self.deck_frame = self.treadmill + '_deck'
        geom = build_geometry(p)
        self.zs = p['belt']['surface_height']     # the treadmill frame is on the belt surface, the model is built on the floor
        self.pivot = geom.pivot
        self.parts = geom.parts + build_wall_parts(p)
        self.incline = 0.0
        self.state = None
        self.ghost_frame = self.declare_parameter('ghost_frame', '').value   # e.g. base_link_gt
        self.est_path = []
        self.pub_est_path = self.create_publisher(Path, '/treadmill/est_path', 1)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self.on_estimate, 10)
        self.broadcaster = TransformBroadcaster(self)
        self.pub = self.create_publisher(MarkerArray, '/treadmill/markers', 1)
        with open(os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config', 'control.yaml')) as f:
            self.setpoint = yaml.safe_load(f)['controller_node']['ros__parameters']['setpoint']
        self.pub_setpoint = self.create_publisher(Marker, '/treadmill/setpoint_marker', 1)
        self.create_timer(1.0, self.publish_setpoint)
        self.create_subscription(JointState, '/treadmill/joint_states', self.on_joint, 10)
        self.create_subscription(TreadmillState, '/treadmill/state', self.on_state, 10)
        self.create_timer(0.05, self.publish_tf)
        self.create_timer(0.2, self.publish_markers)

    def on_joint(self, msg):
        if 'incline_joint' in msg.name:
            self.incline = msg.position[msg.name.index('incline_joint')]

    def on_state(self, msg):
        self.state = msg

    def on_estimate(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        p = PoseStamped()
        p.header = msg.header
        p.pose.position.x, p.pose.position.y = msg.x, msg.y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(msg.yaw / 2), math.cos(msg.yaw / 2)
        if msg.valid:
            self.est_path.append((t, p))
        while self.est_path and t - self.est_path[0][0] > 10.0:
            self.est_path.pop(0)
        path = Path()
        path.header = msg.header
        path.poses = [q for _, q in self.est_path[-300:]]
        self.pub_est_path.publish(path)

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.treadmill
        t.child_frame_id = self.deck_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            float(v) for v in (self.pivot[0], self.pivot[1], self.pivot[2] - self.zs))
        # joint axis is -y: positive angle raises the front
        ay = INCLINE_AXIS[1]
        c, s = math.cos(self.incline / 2), math.sin(self.incline / 2)
        t.transform.rotation.x, t.transform.rotation.y = 0.0, float(ay * s)
        t.transform.rotation.z, t.transform.rotation.w = 0.0, c
        self.broadcaster.sendTransform(t)

    def publish_setpoint(self):
        """Small flat disc at the setpoint x0 on the belt surface (always shown, whatever the other displays)."""
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.treadmill
        m.ns, m.id = 'setpoint', 0
        m.type, m.action = Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y = float(self.setpoint['x']), float(self.setpoint['y'])
        m.pose.position.z = 0.003
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 0.08
        m.scale.z = 0.006
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.1, 0.9
        self.pub_setpoint.publish(m)

    def part_marker(self, i, part, stamp):
        m = Marker()
        m.header.stamp = stamp
        m.ns = part.link
        m.id = i
        m.type = Marker.CUBE if part.shape == 'box' else Marker.CYLINDER
        m.action = Marker.ADD
        on_deck = part.link in ('deck', 'belt')
        m.header.frame_id = self.deck_frame if on_deck else self.treadmill
        c = part.center
        if on_deck:
            c = tuple(a - b for a, b in zip(c, self.pivot))
        else:
            c = (c[0], c[1], c[2] - self.zs)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in c)
        q = rot_to_quat(rpy_to_rot(*part.rpy))
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = (
            float(v) for v in q)
        if part.shape == 'box':
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in part.size)
        else:
            m.scale.x = m.scale.y = 2.0 * float(part.size[0])
            m.scale.z = float(part.size[1])
        color = BELT_COLOR if part.name == 'belt' else part.color
        a = color[3]
        if part.link == 'wall' and part.name != 'window_glass':
            a = WALL_ALPHA
        m.color.r, m.color.g, m.color.b, m.color.a = (float(color[0]), float(color[1]), float(color[2]),
                                                      float(a))
        return m

    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        arr.markers = [self.part_marker(i, p, stamp) for i, p in enumerate(self.parts)]
        text = Marker()
        text.header.stamp = stamp
        text.header.frame_id = self.treadmill
        text.ns = 'status'
        text.id = 0
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.z = 2.0
        text.pose.orientation.w = 1.0
        text.scale.z = 0.14
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        if self.state is None:
            text.text = 'belt -- m/s\nincline -- %'
        else:
            text.text = (f'belt {self.state.speed:.2f} m/s (target {self.state.speed_target:.2f})\n'
                         f'incline {self.state.incline:.1f} % ({self.state.incline_angle_deg:.2f} deg)')
        arr.markers.append(text)
        if self.ghost_frame:        # ground-truth robot outline next to the estimated RobotModel
            g = Marker()
            g.header.stamp = stamp
            g.header.frame_id = self.ghost_frame
            g.ns = 'ghost'
            g.id = 0
            g.type = Marker.CUBE
            g.action = Marker.ADD
            g.pose.position.z = 0.1
            g.pose.orientation.w = 1.0
            g.scale.x, g.scale.y, g.scale.z = 0.51, 0.43, 0.2
            g.color.r, g.color.g, g.color.b, g.color.a = 0.1, 1.0, 0.2, 0.35
            arr.markers.append(g)
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = TreadmillViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
