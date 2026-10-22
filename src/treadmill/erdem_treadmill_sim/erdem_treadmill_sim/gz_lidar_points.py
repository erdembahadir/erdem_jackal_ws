"""Draw the lidar cloud in the Gazebo GUI (as a gz Marker), so points are visible by default.

The Visualize Lidar GUI plugin has no configuration for a default topic; it needs a click in its topic
list. This node does the same job without interaction: it subscribes to the sensor's PointCloudPacked,
places it in the world with the ground-truth robot pose and sends it to the GUI's marker manager.
Only useful with the GUI (the launch file starts it for gui:=true). Pure gz-transport, no ROS.
"""
import argparse
import time

import numpy as np

from erdem_treadmill_sim.ground_truth import GroundTruth, quat_to_rot, rpy_to_rot

NS = 'j100_0000'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default=f'/{NS}/sensors/lidar3d_0/scan/points')
    ap.add_argument('--robot', default=f'{NS}/robot')
    ap.add_argument('--laser-height', type=float, default=0.2975 + 0.047)
    ap.add_argument('--laser-yaw', type=float, default=1.57079)
    ap.add_argument('--stride', type=int, default=6, help='draw every n-th point')
    ap.add_argument('--point-size', type=float, default=0.03)
    a, _ros_args = ap.parse_known_args()      # the launch file appends --ros-args ...

    gt = GroundTruth([a.robot])               # first: registers the pose message classes
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.marker_pb2 import Marker
    from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
    from gz.transport13 import Node

    node = Node()
    R_laser = rpy_to_rot(0.0, 0.0, a.laser_yaw)
    laser = np.array([0.0, 0.0, a.laser_height])
    state = {'last': 0.0}

    def on_cloud(msg):
        try:
            _on_cloud(msg)
        except Exception as e:          # gz-transport swallows callback errors silently
            print(f'gz_lidar_points: {type(e).__name__}: {e}', flush=True)

    def _on_cloud(msg):
        now = time.time()
        if state.get('busy') or now - state['last'] < 0.5:   # one request in flight, <= 2 Hz
            return
        pose = gt.latest(a.robot)
        if pose is None:
            return
        state['last'] = now
        offs = {f.name: f.offset for f in msg.field}
        dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                       'offsets': [offs['x'], offs['y'], offs['z']], 'itemsize': msg.point_step})
        arr = np.frombuffer(msg.data, dtype=dt)
        P = np.stack([arr['x'], arr['y'], arr['z']], 1)[::a.stride].astype(float)
        P = P[np.isfinite(P).all(1)]
        W = pose[1] + (P @ R_laser.T + laser) @ quat_to_rot(pose[2]).T
        m = Marker()
        m.ns = 'lidar3d_0'
        m.id = 1
        m.action = Marker.ADD_MODIFY
        m.type = Marker.POINTS
        m.scale.x = m.scale.y = m.scale.z = a.point_size
        m.material.ambient.r, m.material.ambient.g, m.material.ambient.b, m.material.ambient.a = 0.1, 1.0, 0.2, 1.0
        m.material.diffuse.r, m.material.diffuse.g, m.material.diffuse.b, m.material.diffuse.a = 0.1, 1.0, 0.2, 1.0
        for x, y, z in W:
            pt = m.point.add()
            pt.x, pt.y, pt.z = float(x), float(y), float(z)
        # /marker is a one-way service: the request is delivered but never answered, so the call
        # only returns when the timeout expires; keep it short.
        state['busy'] = True
        node.request('/marker', m, Marker, Empty, 100)
        state['busy'] = False

    node.subscribe(PointCloudPacked, a.topic, on_cloud)
    while True:
        time.sleep(1.0)


if __name__ == '__main__':
    main()
