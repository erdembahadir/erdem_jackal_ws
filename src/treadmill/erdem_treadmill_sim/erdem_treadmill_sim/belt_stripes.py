"""Moving stripes on the belt (Gazebo GUI only): makes the belt motion visible.

N thin visual-only static models (no collision, no inertia) just above the belt surface. They move at the actual
belt speed (/treadmill/state) toward the rear, wrap around inside the belt ends and follow the incline. Their
visuals carry STRIPE_FLAG, which no sensor's visibility_mask contains (lidar and cameras, see clearpath_setup), so
the sensors never see them. The poses are updated with one gz set_pose_vector request at `rate` Hz.
"""
import os

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from erdem_treadmill_description.treadmill_model import INCLINE_AXIS, STRIPE_FLAG, build_geometry, load_params
from erdem_treadmill_msgs.msg import TreadmillState
from erdem_treadmill_sim.ground_truth import WORLD, rot_to_quat, rpy_to_rot

STRIPE_WIDTH = 0.05       # [m] along the belt
STRIPE_LIFT = 0.004       # [m] centre above the belt surface (thickness 0.003)

SDF = '''<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">
<visual name="v"><geometry><box><size>{sx} {sy} 0.003</size></box></geometry>
<material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material>
<visibility_flags>{flag}</visibility_flags></visual></link></model></sdf>'''


class BeltStripes(Node):

    def __init__(self):
        super().__init__('belt_stripes')
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self.Boolean, self.EntityFactory, self.Pose_V = Boolean, EntityFactory, Pose_V
        self.gz = GzNode()
        default_yaml = os.path.join(get_package_share_directory('erdem_treadmill_description'), 'config', 'treadmill.yaml')
        p = load_params(self.declare_parameter('treadmill_yaml', default_yaml).value)
        self.n = int(self.declare_parameter('count', 7).value)
        rate = self.declare_parameter('rate', 15.0).value
        belt = p['belt']
        self.zs = belt['surface_height']
        self.pivot = np.array(build_geometry(p).pivot, dtype=float)
        self.span = belt['length'] - STRIPE_WIDTH           # centres wrap inside the belt ends
        self.pitch = self.span / self.n
        self.sy = belt['width'] - 0.02
        self.names = [f'belt_stripe_{i}' for i in range(self.n)]
        self.phase = 0.0
        self.speed = 0.0
        self.incline = 0.0
        self.last = None
        self.created = False
        self.create_subscription(TreadmillState, '/treadmill/state', lambda m: setattr(self, 'speed', m.speed), 10)
        self.create_subscription(JointState, '/treadmill/joint_states', self.on_joint, 10)
        self.create_timer(1.0 / rate, self.step)
        self.get_logger().info(f'{self.n} stripes, pitch {self.pitch:.3f} m')

    def on_joint(self, msg):
        if 'incline_joint' in msg.name:
            self.incline = msg.position[msg.name.index('incline_joint')]

    def request(self, service, req, req_cls, timeout=1000):
        ok, rep = self.gz.request(service, req, req_cls, self.Boolean, timeout)
        return ok and rep.data

    def create_models(self):
        from gz.msgs10.pose_pb2 import Pose  # noqa: F401
        for name in self.names:
            req = self.EntityFactory()
            req.sdf = SDF.format(name=name, sx=STRIPE_WIDTH, sy=self.sy, flag=STRIPE_FLAG)
            req.allow_renaming = False
            if not self.request(f'/world/{WORLD}/create', req, self.EntityFactory):
                return False
        return True

    def poses(self):
        R = rpy_to_rot(0.0, INCLINE_AXIS[1] * self.incline, 0.0)   # the deck turns about the rear roller (see treadmill_viz)
        qx, qy, qz, qw = rot_to_quat(R)
        out = []
        for i in range(self.n):
            s = (i * self.pitch + self.phase) % self.span - self.span / 2.0
            local = np.array([s, 0.0, self.zs + STRIPE_LIFT])
            out.append((self.pivot + R @ (local - self.pivot), (qx, qy, qz, qw)))
        return out

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last is None else now - self.last
        self.last = now
        if now <= 0.0:
            return
        if not self.created:
            self.created = self.create_models()
            if not self.created:
                return
        if 0.0 < dt < 1.0:
            self.phase = (self.phase - self.speed * dt) % self.span      # the belt surface moves toward the rear
        msg = self.Pose_V()
        for name, (pos, q) in zip(self.names, self.poses()):
            pm = msg.pose.add()
            pm.name = name
            pm.position.x, pm.position.y, pm.position.z = (float(v) for v in pos)
            pm.orientation.x, pm.orientation.y, pm.orientation.z, pm.orientation.w = (float(v) for v in q)
        self.request(f'/world/{WORLD}/set_pose_vector', msg, self.Pose_V, timeout=200)


def main(args=None):
    rclpy.init(args=args)
    node = BeltStripes()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
