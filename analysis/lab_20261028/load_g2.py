"""Load the G2 bag (28 Oct) into numpy arrays: analysis/lab_20261028/g2.npz.  Times: bag receive time [s] (UTC epoch)."""
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/erdem_jackal_data/bags/run_20261028_134254_g2')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'g2.npz')

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=BAG, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
rows = {}
strings = {}
while r.has_next():
    topic, data, t = r.read_next()
    m = deserialize_message(data, get_message(types[topic]))
    t = t * 1e-9
    def add(k, *v):
        rows.setdefault(k, []).append((t,) + tuple(float(x) for x in v))
    if topic == '/treadmill/estimate':
        add('est', m.x, m.y, m.yaw, m.belt_speed, m.belt_speed_variance, m.valid, m.lidar_age, m.v_wheel, m.gyro_bias)
    elif topic == '/treadmill/control_debug':
        add('dbg', m.ex, m.ey, m.eyaw, m.v_b_hat, m.v_cmd, m.w_cmd, m.ff, m.p_x, m.i_x, m.p_yaw, m.p_y, m.sat_v, m.sat_w, m.valid,
            m.freeze, m.reentry, {'run': 0, 'low_speed': 1, 'invalid': 2, 'disengaged': 3}.get(m.mode, 4))
    elif topic == '/treadmill/state':
        add('belt', m.speed, m.speed_target, getattr(m, 'incline', 0.0))
    elif topic == '/treadmill/lidar_pose':
        add('lidar', m.x, m.y, m.yaw, m.fitness, m.inlier_ratio, m.latency_ms, m.processing_ms, m.valid)
    elif topic in ('/j100_0948/cmd_vel', '/j100_0948/platform/cmd_vel', '/treadmill/cmd_vel_raw'):
        add({'/j100_0948/cmd_vel': 'sup', '/j100_0948/platform/cmd_vel': 'mux', '/treadmill/cmd_vel_raw': 'raw'}[topic],
            m.twist.linear.x, m.twist.angular.z)
    elif topic == '/j100_0948/platform/joint_states':
        add('js', *m.velocity, *m.position)
    elif topic == '/j100_0948/sensors/imu_0/data':
        add('imu', m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y)
    elif topic == '/j100_0948/platform/odom':
        add('odom', m.twist.twist.linear.x, m.twist.twist.angular.z)
    elif topic == '/j100_0948/platform/emergency_stop':
        add('estop_hw', m.data)
    elif topic in ('/treadmill/supervisor_status', '/treadmill/controller/status', '/treadmill/supervisor_event',
                   '/treadmill/estop_request', '/treadmill/lidar_rejects'):
        strings.setdefault(topic.split('/')[-1], []).append((t, str(m.data)))
arr = {k: np.array(v) for k, v in rows.items()}
for k, v in strings.items():
    arr['s_' + k + '_t'] = np.array([a for a, _ in v])
    arr['s_' + k] = np.array([b for _, b in v])
np.savez(OUT, **arr)
print({k: v.shape for k, v in arr.items()})
if 'js' in arr:
    print('joint order (velocity then position):', [n for n in ['see bag']])
