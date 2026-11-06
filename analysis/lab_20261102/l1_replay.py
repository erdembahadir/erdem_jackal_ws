"""Offline localizer replay on the L1 bag: levelling as recorded vs frozen.  No ROS node, no network: this PC's ROS environment points at the robot's zenoh
router, so the real node must not run here; l1_replay.cpp is the node's scan path around the same registration.hpp, and the scans go through a pipe.
Same guess for both (the bag's estimate at the scan's receive time, or the bag pose), parameters from estimator.yaml.  Frozen g = mean accelerometer of the replay window.
  g++ -O2 -std=c++17 -fopenmp -I src/treadmill/erdem_treadmill_estimator/include -I/usr/include/eigen3 <small_gicp include> analysis/lab_20261102/l1_replay.cpp -o <bin>
  python3 analysis/lab_20261102/l1_replay.py <bin> <out.csv> [max_scans]
"""
import os
import struct
import subprocess
import sys

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from common import BAGS, HERE, L1, read

SCANS = '/j100_0948/sensors/lidar3d_0/points'
TAU_DEFAULT = 0.5


def main(binary, out, max_scans=None):
    root = os.path.join(HERE, '..', '..', 'src', 'treadmill', 'erdem_treadmill_estimator', 'config')
    c = yaml.safe_load(open(os.path.join(root, 'estimator.yaml')))['lidar_localizer']['ros__parameters']
    c.update(yaml.safe_load(open(os.path.join(root, 'estimator_robot.yaml')))['lidar_localizer']['ros__parameters'])
    args = [c['laser_yaw'], c['laser_z'], c['min_range'], c['max_range'], *c['body_min'], *c['body_max'], c['z_min'], c['z_max'], *c['roi_min'], *c['roi_max'],
            c['source_voxel'], c['reference_knn'], c['source_knn'], c['icp_max_iterations'], c['icp_corr_dist_start'], c['icp_corr_dist_end'], c['huber_delta'], c['inlier_dist']]
    d, _, _ = read(L1, ['/j100_0948/sensors/imu_0/data', '/treadmill/estimate', '/treadmill/lidar_pose'])
    imu = d['/j100_0948/sensors/imu_0/data']
    tr = np.array([t for t, _ in imu])
    st = np.array([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec for _, m in imu])
    a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for _, m in imu])
    g = np.empty_like(a)                    # on_imu of the node: g += alpha (a - g), alpha from the stamps
    g[0] = a[0]
    for i in range(1, len(a)):
        al = min(1.0, max(0.0, (st[i] - st[i - 1]) / TAU_DEFAULT))
        g[i] = (1 - al) * g[i - 1] + al * a[i]
    lp = d['/treadmill/lidar_pose']
    frozen = a[(tr >= lp[0][0]) & (tr <= lp[-1][0])].mean(axis=0)
    print('frozen g', frozen, 'pitch deg', np.degrees(np.arctan2(-frozen[0], np.hypot(frozen[1], frozen[2]))), 'roll deg', np.degrees(np.arctan2(frozen[1], frozen[2])), flush=True)
    est = [(t, m) for t, m in d['/treadmill/estimate'] if m.valid]
    te = np.array([t for t, _ in est])
    pose_by_stamp = {m.header.stamp.sec * 10**9 + m.header.stamp.nanosec: m for _, m in lp}

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=BAGS + L1, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[SCANS]))
    with open(out, 'w') as fh:
        p = subprocess.Popen([binary, BAGS + L1 + '.reference.pcd'] + [str(x) for x in args], stdin=subprocess.PIPE, stdout=fh)
        n = 0
        while r.has_next():
            _, data, t = r.read_next()
            m = deserialize_message(data, PointCloud2)
            key = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            if key not in pose_by_stamp:     # the node produced no pose (before the reference existed, or capture scans)
                continue
            i = max(0, np.searchsorted(tr, t * 1e-9) - 1)
            k = np.searchsorted(te, t * 1e-9) - 1
            if k >= 0 and t * 1e-9 - te[k] < 0.5:
                gs = (est[k][1].x, est[k][1].y, est[k][1].yaw)
            else:
                b = pose_by_stamp[key]
                gs = (b.x, b.y, b.yaw)
            off = {f.name: f.offset for f in m.fields}
            buf = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)
            xyz = np.stack([np.frombuffer(buf[:, off[c]:off[c] + 4].tobytes(), dtype='<f4') for c in 'xyz'], axis=1)
            p.stdin.write(struct.pack('<10d', key * 1e-9, *g[i], *frozen, *gs) + struct.pack('<Q', len(xyz)) + xyz.tobytes())
            n += 1
            if max_scans and n >= max_scans:
                break
        p.stdin.close()
        p.wait()
    print('scans', n)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else None)
