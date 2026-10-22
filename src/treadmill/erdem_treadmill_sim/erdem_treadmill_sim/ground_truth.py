"""Gazebo ground truth (gz-transport) and small rotation helpers shared by the sim tools."""
import math
import threading

import numpy as np

WORLD = 'lab_treadmill'


def quat_to_rot(q):
    """(w, x, y, z) -> 3x3 rotation matrix."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """3x3 rotation matrix -> (x, y, z, w) (ROS order)."""
    t = np.trace(R)
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0] * 4
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def rpy_to_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), \
        math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class GroundTruth:
    """Latest and recent poses by entity name from gz dynamic_pose/info.

    Poses are (sim time [s], position (3,), quaternion (w, x, y, z)). Top-level models are in the
    world frame, which is the treadmill frame (the treadmill model sits at the world origin)."""

    def __init__(self, names, world=WORLD, keep=4000):
        from gz.msgs10.pose_pb2 import Pose  # noqa: F401  (registers the nested message class)
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self.names = set(names)
        self.keep = keep
        self.lock = threading.Lock()
        self.series = {n: [] for n in names}
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._cb)

    def _cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            for p in msg.pose:
                if p.name in self.names:
                    self.series[p.name].append(
                        (t, np.array([p.position.x, p.position.y, p.position.z]),
                         (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)))
                    del self.series[p.name][:-self.keep]

    def latest(self, name):
        with self.lock:
            return self.series[name][-1] if self.series[name] else None

    def window(self, name, t0, t1):
        with self.lock:
            return [s for s in self.series[name] if t0 <= s[0] <= t1]
