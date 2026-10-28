"""Light-weight RViz relay for watching the real robot from the PC over Wi-Fi (runs ON the robot).

Publishes only small messages, all under /treadmill/viz/ (the PC subscribes to nothing else):
  /treadmill/viz/cloud    PointCloud2 xyz float32, frame viz/base_link: the lidar cloud cropped around the treadmill and
                          voxel-downsampled to ~max_points (adaptive voxel), at `rate` Hz
  /treadmill/viz/markers  MarkerArray, frame viz/treadmill: belt outline, hood, supervisor warn / fault limits for the footprint,
                          setpoint footprint, estimated footprint (colour = supervisor state), fault-walk envelope band, text
  /treadmill/viz/tf       tf2_msgs/TFMessage viz/treadmill -> viz/base_link (from /treadmill/estimate).  A separate topic and
                          frame prefix: nothing is added to the robot's TF tree (/<ns>/tf) or to /tf.  RViz on the PC remaps
                          /tf to it (rviz/treadmill_robot.rviz, docs/BRINGUP.md).
Cost on the robot: the cloud is received serialized (raw) and only the scans used (`rate` of 10 Hz) are deserialized; crop and
stride before the voxel grid; the process lowers its own priority (`nice`, default 10) below the estimator.
Reads: the lidar cloud, /treadmill/estimate, /treadmill/control_debug, /treadmill/supervisor_status,
/treadmill/controller/status.  Commands nothing, reads no belt data.

  ros2 run erdem_treadmill_tools viz_relay --ros-args -p robot_ns:=j100_0948
  (or estimator_robot.launch.py viz:=true)
"""
import math
import os

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
TREADMILL, BASE = 'viz/treadmill', 'viz/base_link'
MODES = {'run': 'run', 'low_speed': 'low speed', 'invalid': 'INVALID', 'disengaged': 'disengaged', 'ff': 'ff'}


def walk_excursion(v0, walk, ramp, key, a_key, alarm=0.5, delay=0.10, tau=0.086, dt=0.005, t_end=12.0):
    """Forward / rearward travel [m] of an open-loop fault walk (analysis/robot_bringup/walk_model.py, same model)."""
    x = xmin = xmax = 0.0
    vw = v0
    hist = []
    nd = int(delay / dt)
    for i in range(int(t_end / dt)):
        t = i * dt
        vb = v0 if t < alarm + key else max(0.0, v0 - a_key * (t - alarm - key))
        hist.append(v0 if t < walk else max(0.0, v0 - ramp * (t - walk)))
        vw += (hist[max(0, len(hist) - 1 - nd)] - vw) * dt / tau
        x += (vw - vb) * dt
        xmin, xmax = min(xmin, x), max(xmax, x)
    return xmax, -xmin


def color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def rect(x0, x1, y0, y1, z=0.0):
    return [Point(x=float(x), y=float(y), z=float(z)) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]


class VizRelay(Node):
    def __init__(self):
        super().__init__('viz_relay')
        p = lambda n, v: self.declare_parameter(n, v).value
        ns = p('robot_ns', 'j100_0948')
        os.nice(p('nice', 10))                                          # below the estimator (lower priority)
        self.max_crop_points = p('max_crop_points', 20000)              # stride the cropped cloud to this before the voxel grid
        self.period = 1.0 / p('rate', 5.0)
        self.max_points = p('max_points', 1500)
        self.voxel = p('voxel', 0.06)                                   # [m] start value, adapted to max_points
        self.crop = [p('crop.x', [-1.6, 2.6]), p('crop.y', [-1.2, 1.2]), p('crop.z', [-0.25, 1.8])]   # base_link frame [m]
        self.laser_z, self.laser_yaw = p('laser_z', 0.3445), p('laser_yaw', 1.57079)   # estimator_robot.yaml extrinsics
        # geometry and margins: same values as control.yaml (supervisor) and the measured belt
        self.rear, self.front, self.side = p('geometry.rear_edge_x', -0.70), p('geometry.front_obstacle_x', 0.70), p('geometry.side_edge_y', 0.25)
        self.half_l, self.half_w = 0.5 * p('geometry.robot_length', 0.508), 0.5 * p('geometry.robot_width', 0.43)
        self.x_warn, self.x_fault, self.y_warn, self.y_fault = p('margins.x_warn', 0.10), p('margins.x_estop', 0.05), p('margins.y_warn', 0.015), p('margins.y_estop', 0.005)
        self.sp = (p('setpoint.x', 0.03), p('setpoint.y', 0.0), p('setpoint.yaw', 0.0))
        # fault-walk envelope (estimate lost): walk time / ramp from control_robot.yaml, key pulled key_window s after the alarm
        walk, ramp = p('fault_walk_time', 1.5), p('fault_ramp_decel', 0.5)
        keys, a_keys = p('envelope.key_window', [0.5, 2.0]), p('envelope.belt_stop_decel', [0.20, 0.44])
        self.env_v = np.arange(0.0, 0.81, 0.05)
        ex = [[walk_excursion(v, walk, ramp, k, a) for k in np.linspace(keys[0], keys[1], 4) for a in a_keys] for v in self.env_v]
        self.env_fwd = np.array([max(e[0] for e in row) for row in ex])
        self.env_back = np.array([max(e[1] for e in row) for row in ex])
        self.est = None
        self.dbg = None
        self.sup = ''
        self.mode = ''
        self.last_cloud = 0.0
        self.create_subscription(PointCloud2, f'/{ns}/sensors/lidar3d_0/points', self.on_cloud, qos_profile_sensor_data, raw=True)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', lambda m: setattr(self, 'est', m), 10)
        self.create_subscription(ControlDebug, '/treadmill/control_debug', lambda m: setattr(self, 'dbg', m), 10)
        self.create_subscription(String, '/treadmill/supervisor_status', lambda m: setattr(self, 'sup', m.data), 10)
        self.create_subscription(String, '/treadmill/controller/status', lambda m: setattr(self, 'mode', m.data), LATCHED)
        self.pub_cloud = self.create_publisher(PointCloud2, '/treadmill/viz/cloud', 1)
        self.pub_markers = self.create_publisher(MarkerArray, '/treadmill/viz/markers', 1)
        self.pub_tf = self.create_publisher(TFMessage, '/treadmill/viz/tf', 10)
        self.create_timer(self.period, self.tick)
        self.get_logger().info(f'viz relay: {ns} cloud -> /treadmill/viz/* at {1 / self.period:.0f} Hz, <= {self.max_points} points')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cloud(self, raw_msg):
        if self.now_s() - self.last_cloud < self.period * 0.9:      # 10 Hz lidar -> `rate` Hz; skipped scans are never deserialized
            return
        self.last_cloud = self.now_s()
        m = deserialize_message(raw_msg, PointCloud2)
        names = {f.name: f.offset for f in m.fields}
        if not all(k in names for k in 'xyz'):
            return
        n = m.width * m.height
        raw = np.frombuffer(m.data, dtype=np.uint8, count=n * m.point_step).reshape(n, m.point_step)
        xyz = np.stack([raw[:, names[k]:names[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], axis=1)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        c, s = math.cos(self.laser_yaw), math.sin(self.laser_yaw)                  # lidar -> base_link (extrinsics)
        b = np.empty_like(xyz)
        b[:, 0] = c * xyz[:, 0] - s * xyz[:, 1]
        b[:, 1] = s * xyz[:, 0] + c * xyz[:, 1]
        b[:, 2] = xyz[:, 2] + self.laser_z
        (x0, x1), (y0, y1), (z0, z1) = self.crop
        b = b[(b[:, 0] > x0) & (b[:, 0] < x1) & (b[:, 1] > y0) & (b[:, 1] < y1) & (b[:, 2] > z0) & (b[:, 2] < z1)]
        if len(b) > self.max_crop_points:
            b = b[:: int(math.ceil(len(b) / self.max_crop_points))]
        v = self.voxel
        for _ in range(4):                                                         # adaptive voxel grid, first point per voxel
            _, idx = np.unique(np.floor(b / v).astype(np.int32), axis=0, return_index=True)
            if len(idx) <= self.max_points:
                break
            v *= math.sqrt(len(idx) / self.max_points) * 1.05
        self.voxel = max(0.03, min(v, 0.3))
        pts = b[np.sort(idx)][: self.max_points].astype(np.float32)
        out = PointCloud2()
        out.header.stamp = m.header.stamp
        out.header.frame_id = BASE
        out.height, out.width = 1, len(pts)
        out.fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, k in enumerate('xyz')]
        out.point_step, out.row_step = 12, 12 * len(pts)
        out.is_dense = True
        out.data = pts.tobytes()
        self.pub_cloud.publish(out)

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        e = self.est
        if e is not None:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, TREADMILL, BASE
            t.transform.translation.x, t.transform.translation.y = e.x, e.y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(e.yaw / 2), math.cos(e.yaw / 2)
            self.pub_tf.publish(TFMessage(transforms=[t]))
        self.pub_markers.publish(self.markers(stamp, e))

    def marker(self, stamp, mid, kind, frame=TREADMILL, **kw):
        m = Marker()
        m.header.stamp, m.header.frame_id = stamp, frame
        m.ns, m.id, m.type, m.action = 'treadmill', mid, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.lifetime = Duration(sec=2)
        for k, v in kw.items():
            setattr(m, k, v)
        return m

    def lines(self, stamp, mid, points, col, width=0.01, frame=TREADMILL):
        m = self.marker(stamp, mid, Marker.LINE_STRIP, frame, color=col, points=points)
        m.scale.x = width
        return m

    def markers(self, stamp, e):
        hl, hw = self.half_l, self.half_w
        ms = [
            self.lines(stamp, 0, rect(self.rear, self.front, -self.side, self.side), color(1, 1, 1), 0.015),       # belt
            # footprint must stay inside: warn (yellow) / fault (red), yaw 0
            self.lines(stamp, 1, rect(self.rear + self.x_warn, self.front - self.x_warn, -self.side + self.y_warn, self.side - self.y_warn, 0.005), color(1, 0.85, 0), 0.006),
            self.lines(stamp, 2, rect(self.rear + self.x_fault, self.front - self.x_fault, -self.side + self.y_fault, self.side - self.y_fault, 0.01), color(1, 0.1, 0.1), 0.006),
            self.lines(stamp, 3, rect(self.sp[0] - hl, self.sp[0] + hl, self.sp[1] - hw, self.sp[1] + hw, 0.02), color(0.2, 0.6, 1, 0.9), 0.008),   # setpoint
        ]
        hood = self.marker(stamp, 4, Marker.CUBE, color=color(0.5, 0.5, 0.5, 0.5))
        hood.pose.position.x, hood.pose.position.z = self.front + 0.2, 0.06
        hood.scale.x, hood.scale.y, hood.scale.z = 0.4, 2 * self.side + 0.16, 0.12
        ms.append(hood)
        fault = self.sup.startswith('fault') or self.sup == 'estop'
        if e is not None:
            col = color(1, 0.1, 0.1) if fault else color(1, 0.6, 0) if self.sup == 'hold' or not e.valid else color(0.1, 1, 0.2)
            ms.append(self.lines(stamp, 5, rect(-hl, hl, -hw, hw, 0.03), col, 0.012, BASE))                             # robot
            ms.append(self.lines(stamp, 8, [Point(x=0.0, y=0.0, z=0.03), Point(x=hl + 0.12, y=0.0, z=0.03)], col, 0.012, BASE))  # heading
            vb = max(0.0, e.belt_speed)
            fwd, back = np.interp(vb, self.env_v, self.env_fwd), np.interp(vb, self.env_v, self.env_back)
            band = self.marker(stamp, 6, Marker.CUBE, color=color(1, 0.5, 0, 0.18))                                 # walk envelope
            x0, x1 = e.x - hl - back, e.x + hl + fwd
            band.pose.position.x, band.pose.position.y, band.pose.position.z = (x0 + x1) / 2, e.y, 0.005
            band.scale.x, band.scale.y, band.scale.z = x1 - x0, 2 * hw, 0.01
            ms.append(band)
        d = self.dbg
        if e is None:
            text = 'no estimate'
        else:
            ex, ey = e.x - self.sp[0], e.y - self.sp[1]
            eyaw = math.degrees(math.remainder(e.yaw - self.sp[2], 2 * math.pi))
            mode = 'engaged' if self.mode == 'engaged' else 'disengaged'
            cm = MODES.get(d.mode, d.mode) if d is not None else '?'
            text = (f'x {1e3 * ex:+.0f} mm  y {1e3 * ey:+.0f} mm  yaw {eyaw:+.1f} deg\n'
                    f'vb_hat {e.belt_speed:.3f} m/s  est {"OK" if e.valid else "INVALID"}\n'
                    f'{mode} / {cm}  sup {self.sup or "?"}' + ('\n!!! PULL THE SAFETY KEY !!!' if fault else ''))
        tm = self.marker(stamp, 7, Marker.TEXT_VIEW_FACING, color=color(1, 0.2, 0.2) if fault else color(1, 1, 1), text=text)
        tm.pose.position.x, tm.pose.position.z = self.rear - 0.15, 0.9
        tm.scale.z = 0.09
        ms.append(tm)
        return MarkerArray(markers=ms)


def main():
    rclpy.init()
    n = VizRelay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
