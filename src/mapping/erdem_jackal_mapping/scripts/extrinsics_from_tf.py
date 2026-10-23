#!/usr/bin/env python3
"""Lidar -> IMU extrinsics for FAST-LIO from the robot's /tf_static, with a gravity check of the IMU.

usage (ON the robot, robot stationary on level floor, workspace + /etc/clearpath/setup.bash sourced):
  python3 extrinsics_from_tf.py [--imu /j100_0948/sensors/camera_0/imu/data] [--imu-frame camera_0_imu_link]
                                [--lidar-frame lidar3d_0_laser_link] [--ns /j100_0948] [--seconds 6]

FAST-LIO wants extrinsic_T / extrinsic_R = pose of the LIDAR in the IMU frame (p_imu = R p_lidar + T).
* The ZED wrapper on this robot publishes no transform for camera_0_imu_link (not in tf_static, not in tf), so the IMU
  frame is taken as camera_0_camera_center (ZED convention: imu frame aligned with the camera frame; the real IMU sits a
  few cm from the camera centre, which is below what matters for a lidar-inertial filter - and FAST-LIO can refine it).
* The rotation is checked against gravity: with the lidar level (it sits on base_link), 'up' in the IMU frame must equal
  third column of R.  The tf tree says the camera is pitched down 2.9 deg (fath_pivot), the ZED accelerometer says otherwise
  when the pivot is not at its URDF angle; the printed gravity-corrected R replaces the tf rotation in that case.
Prints the YAML lines for config/fastlio_xt32.yaml.
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage


def mat(t):
    x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return M


def rodrigues(a, b):
    """Minimal rotation taking unit vector a to unit vector b."""
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1.0 / (1.0 + c))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ns', default='/j100_0948')
    ap.add_argument('--imu', default='/j100_0948/sensors/camera_0/imu/data')
    ap.add_argument('--imu-frame', default='camera_0_imu_link')
    ap.add_argument('--lidar-frame', default='lidar3d_0_laser_link')
    ap.add_argument('--seconds', type=float, default=6.0)
    a = ap.parse_args()
    rclpy.init()
    n = Node('extrinsics_from_tf')
    edges, acc = {}, []

    def on_tf(m):
        for t in m.transforms:
            edges[t.child_frame_id] = (t.header.frame_id, mat(t.transform))

    q = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    n.create_subscription(TFMessage, a.ns + '/tf_static', on_tf, q)
    n.create_subscription(Imu, a.imu, lambda m: acc.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]),
                          qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        rclpy.spin_once(n, timeout_sec=0.05)

    def to_root(f):
        M = np.eye(4)
        while f in edges:
            p, Mp = edges[f]
            M = Mp @ M
            f = p
        return f, M

    rl, Ml = to_root(a.lidar_frame)
    imu_frame = a.imu_frame
    ri, Mi = to_root(imu_frame)
    if ri != rl:
        print(f'{imu_frame} is not connected to {a.lidar_frame} in tf_static; using camera_0_camera_center as the IMU frame')
        imu_frame = 'camera_0_camera_center'
        ri, Mi = to_root(imu_frame)
    X = np.linalg.inv(Mi) @ Ml                    # lidar in the IMU frame
    R0, T = X[:3, :3], X[:3, 3]
    print(f'tf: lidar in {imu_frame}: T = {np.round(T, 4).tolist()}, R =\n{np.round(R0, 5)}')
    R = R0
    if len(acc) > 100:
        g = np.mean(acc, axis=0)
        up_meas = g / np.linalg.norm(g)
        up_tf = R0[:, 2]                          # lidar z axis (up, lidar level) expressed in the IMU frame
        ang = np.degrees(np.arccos(np.clip(np.dot(up_meas, up_tf), -1, 1)))
        print(f'IMU: {len(acc)} samples, mean acc {np.round(g, 3).tolist()} (|g| = {np.linalg.norm(g):.3f}); '
              f'angle between measured up and the tf-implied up: {ang:.2f} deg')
        R = rodrigues(up_tf, up_meas) @ R0
        print(f'gravity-corrected R (tf rotation turned by {ang:.2f} deg about the roll/pitch axis only; yaw kept from tf):\n{np.round(R, 6)}')
    else:
        print('no IMU samples: gravity check skipped')
    print('\nextrinsic_T: [%.5f, %.5f, %.5f]' % tuple(T))
    print('extrinsic_R: [' + ', '.join('%.6f' % v for v in R.flatten()) + ']')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
