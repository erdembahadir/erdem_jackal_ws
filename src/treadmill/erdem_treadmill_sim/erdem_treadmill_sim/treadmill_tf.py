"""Ground-truth stand-in for the station-keeping estimator: publishes TF treadmill -> odom.

REP-105 style: 'treadmill' plays the role of 'map'. The robot's own TF tree provides odom -> base_link;
this node sets treadmill -> odom so that treadmill -> base_link equals the Gazebo ground-truth pose.
The estimator will later publish the same transform; disable this node with the launch argument
`treadmill_tf:=false`. The treadmill frame lies on the belt surface (floor + surface_height), so z below is relative to it.
Run with /tf remapped to the robot namespace (the launch file does).

With the parameter `gt_child_frame` (e.g. base_link_gt) the ground truth is published as
treadmill -> <gt_child_frame> instead, so it can be shown next to the estimator's treadmill -> odom.

Also publishes the last `path_seconds` of ground truth as nav_msgs/Path on /treadmill/gt_path.
"""
import os

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from erdem_treadmill_description.treadmill_model import load_params
from erdem_treadmill_sim.ground_truth import GroundTruth, quat_to_rot, rot_to_quat


def to_matrix(t):
    q = t.transform.rotation
    T = np.eye(4)
    T[:3, :3] = quat_to_rot((q.w, q.x, q.y, q.z))
    T[:3, 3] = (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
    return T


class TreadmillTf(Node):

    def __init__(self):
        super().__init__('treadmill_tf')
        self.treadmill = self.declare_parameter('treadmill_frame', 'treadmill').value
        self.odom = self.declare_parameter('odom_frame', 'odom').value
        self.base = self.declare_parameter('base_frame', 'base_link').value
        entity = self.declare_parameter('robot_entity', 'j100_0000/robot').value
        # Gazebo's world frame is on the floor; the treadmill frame is on the belt surface (0 % incline)
        default_yaml = os.path.join(get_package_share_directory('erdem_treadmill_description'), 'config', 'treadmill.yaml')
        self.surface_z = load_params(self.declare_parameter('treadmill_yaml', default_yaml).value)['belt']['surface_height']
        self.gt_child = self.declare_parameter('gt_child_frame', '').value
        self.path_seconds = self.declare_parameter('path_seconds', 10.0).value
        rate = self.declare_parameter('rate', 50.0).value
        self.entity = entity
        self.gt = GroundTruth([entity])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.pub_path = self.create_publisher(Path, '/treadmill/gt_path', 1)
        self.path = []                       # [(t, PoseStamped)]
        self.create_timer(1.0 / rate, self.step)
        self.create_timer(0.1, self.publish_path)

    def step(self):
        gt = self.gt.latest(self.entity)
        if gt is None:
            return
        T_tb = np.eye(4)                     # treadmill -> base_link (ground truth)
        T_tb[:3, :3] = quat_to_rot(gt[2])
        T_tb[:3, 3] = gt[1] - np.array([0.0, 0.0, self.surface_z])
        if self.gt_child:
            T_to = T_tb
        else:
            try:
                odom_base = self.buffer.lookup_transform(self.odom, self.base, Time())
            except Exception:                # tf not up yet
                return
            T_to = T_tb @ np.linalg.inv(to_matrix(odom_base))
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.treadmill
        msg.child_frame_id = self.gt_child or self.odom
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = \
            (float(v) for v in T_to[:3, 3])
        q = rot_to_quat(T_to[:3, :3])
        msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, \
            msg.transform.rotation.w = (float(v) for v in q)
        self.broadcaster.sendTransform(msg)

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.treadmill
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in gt[1] - np.array([0.0, 0.0, self.surface_z]))
        w, x, y, z = gt[2]
        pose.pose.orientation.w, pose.pose.orientation.x = float(w), float(x)
        pose.pose.orientation.y, pose.pose.orientation.z = float(y), float(z)
        if not self.path or gt[0] - self.path[-1][0] >= 0.05:
            self.path.append((gt[0], pose))
        while self.path and gt[0] - self.path[0][0] > self.path_seconds:
            self.path.pop(0)

    def publish_path(self):
        if not self.path:
            return
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.treadmill
        msg.poses = [p for _, p in self.path]
        self.pub_path.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TreadmillTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
