"""Replay the G2 bag's wheel, IMU and lidar_pose messages into the real treadmill_ekf (robot config, private domain, sim clock)
with the lidar_pose stamps shifted by --offset seconds; record the belt-speed estimate and x.  Open loop: the commands are the
recorded ones, so this only shows what the estimator makes of the same data with another lidar time alignment.

  python3 replay_ekf_offset.py --offset 0.14 --t0 95 --t1 125     (ROS_DOMAIN_ID private, no zenoh)
"""
import argparse, os, subprocess, time
import numpy as np
import rclpy, rosbag2_py
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Imu
from erdem_treadmill_msgs.msg import LidarPose, TreadmillEstimate
from ament_index_python.packages import get_package_share_directory, get_package_prefix

ap = argparse.ArgumentParser(); ap.add_argument('--offset', type=float, default=0.0); ap.add_argument('--t0', type=float, default=95)
ap.add_argument('--t1', type=float, default=125)
ap.add_argument('--ekf-offset', type=float, default=None, help='set the EKF parameter lidar_time_offset instead of shifting stamps'); ap.add_argument('--bag', default='~/erdem_jackal_data/bags/run_20261028_134254_g2')
a = ap.parse_args()
assert os.environ.get('RMW_IMPLEMENTATION') != 'rmw_zenoh_cpp' and os.environ.get('ROS_DOMAIN_ID') not in (None, '0'), 'private domain only'
NS = 'j100_0948'
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(a.bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{NS}/platform/joint_states', f'/{NS}/sensors/imu_0/data', '/treadmill/lidar_pose']))
msgs = []; T0 = None
while r.has_next():
    tp, data, t = r.read_next(); t *= 1e-9
    T0 = T0 or t
    if T0 + a.t0 - 3 <= t <= T0 + a.t1:
        msgs.append((t, tp, data))
share = get_package_share_directory('erdem_treadmill_estimator')
exe = os.path.join(get_package_prefix('erdem_treadmill_estimator'), 'lib', 'erdem_treadmill_estimator', 'treadmill_ekf')
ekf = subprocess.Popen([exe, '--ros-args', '--params-file', os.path.join(share, 'config', 'estimator.yaml'), '--params-file',
                        os.path.join(share, 'config', 'estimator_robot.yaml'), '-p', 'use_sim_time:=true', '-p', 'publish_tf:=false',
                        '-p', 'belt_speed_initial:=0.278']
                       + (['-p', f'lidar_time_offset:={a.ekf_offset}'] if a.ekf_offset is not None else []), stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
rclpy.init(); n = rclpy.create_node('ekf_replay')
pc = n.create_publisher(Clock, '/clock', 10)
pj = n.create_publisher(JointState, f'/{NS}/platform/joint_states', 50)
pi = n.create_publisher(Imu, f'/{NS}/sensors/imu_0/data', qos_profile_sensor_data)
pl = n.create_publisher(LidarPose, '/treadmill/lidar_pose', 10)
out = []
n.create_subscription(TreadmillEstimate, '/treadmill/estimate', lambda m: out.append((m.header.stamp.sec + m.header.stamp.nanosec*1e-9, m.x, m.belt_speed, m.valid)), 100)
lid = []
time.sleep(2.0)
def clk(t):
    c = Clock(); c.clock.sec, c.clock.nanosec = int(t), int((t % 1)*1e9); pc.publish(c)
clk(msgs[0][0]); time.sleep(0.5)
for t, tp, data in msgs:
    clk(t)
    if tp.endswith('joint_states'):
        pj.publish(deserialize_message(data, JointState))
    elif tp.endswith('imu_0/data'):
        pi.publish(deserialize_message(data, Imu))
    else:
        m = deserialize_message(data, LidarPose)
        lid.append((t, m.x))
        s = m.header.stamp.sec + m.header.stamp.nanosec*1e-9 + a.offset
        m.header.stamp.sec, m.header.stamp.nanosec = int(s), int((s % 1)*1e9); pl.publish(m)
    rclpy.spin_once(n, timeout_sec=0.0); time.sleep(0.004)
for _ in range(50): rclpy.spin_once(n, timeout_sec=0.01)
ekf.terminate(); ekf.wait()
o = np.array(out); w = (o[:,0] > T0 + a.t0) & (o[:,0] < T0 + a.t1)
tag = f'param_{a.ekf_offset:+.2f}' if a.ekf_offset is not None else f'offset_{a.offset:+.2f}'
np.save(f'replay_{tag}.npy', o[w] - [T0, 0, 0, 0])
lid = np.array(lid)
# estimate x vs the lidar pose x (lidar interpolated at the estimate's time, shifted by the fitted 0.19 s)
xl = np.interp(o[w, 0] - 0.155 + 0.19, lid[:, 0], lid[:, 1])
print(f'{tag}: belt-speed estimate mean {o[w,2].mean():.3f} std {o[w,2].std():.3f} m/s; estimate x std {1e3*o[w,1].std():.1f} mm '
      f'(lidar x std {1e3*lid[(lid[:,0] > T0 + a.t0) & (lid[:,0] < T0 + a.t1), 1].std():.1f} mm); valid {100*o[w,3].mean():.0f} %')
