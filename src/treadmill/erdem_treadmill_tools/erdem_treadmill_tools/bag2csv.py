"""Export a sysid (or any) bag to CSV for MATLAB.

  ros2 run erdem_treadmill_tools bag2csv <bag_dir> [--out DIR] [--rate 50] [--wheel-radius 0.098] [--track 0.56339]

Time base: the bag receive time of every message (one clock for all topics), or --header-stamps.
Writes <out>/<topic>.csv for the known message types (TwistStamped, JointState, Imu, Odometry, BatteryState, String)
and <out>/sysid.csv: commands and measurements on one time base (`rate` Hz, linear interpolation, time from the first
command), columns t, v_cmd, w_cmd, v_wheel, w_wheel, w_imu, v_odom, w_odom.  Wheel speeds come from joint_states:
v = r (wl + wr) / 2, w = r (wr - wl) / track; track = wheel_separation * wheel_separation_multiplier of the
platform controller (0.37559 * 1.5 on the J100, the effective skid-steer track).  out defaults to <bag_dir>/csv.
"""
import argparse
import csv
import os
import re

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

LEFT = ('front_left_wheel_joint', 'rear_left_wheel_joint')
RIGHT = ('front_right_wheel_joint', 'rear_right_wheel_joint')


def stamp(msg, t_bag, use_header):
    h = getattr(msg, 'header', None) if use_header else None
    if h is not None and (h.stamp.sec or h.stamp.nanosec):
        return h.stamp.sec + 1e-9 * h.stamp.nanosec
    return t_bag


def rows_for(type_name, msg, t):
    if type_name.endswith('TwistStamped'):
        return ['t', 'v', 'w'], [t, msg.twist.linear.x, msg.twist.angular.z]
    if type_name.endswith('JointState'):
        names = list(msg.name)
        vel = dict(zip(names, msg.velocity)) if len(msg.velocity) == len(names) else {}
        pos = dict(zip(names, msg.position)) if len(msg.position) == len(names) else {}
        cols = [n for n in LEFT + RIGHT]
        return (['t'] + [f'{c}_vel' for c in cols] + [f'{c}_pos' for c in cols],
                [t] + [vel.get(c, np.nan) for c in cols] + [pos.get(c, np.nan) for c in cols])
    if type_name.endswith('Imu'):
        return (['t', 'wx', 'wy', 'wz', 'ax', 'ay', 'az'],
                [t, msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                 msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
    if type_name.endswith('Odometry'):
        return ['t', 'vx', 'vy', 'wz'], [t, msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z]
    if type_name.endswith('BatteryState'):
        return ['t', 'percentage', 'voltage', 'current'], [t, msg.percentage, msg.voltage, msg.current]
    if type_name.endswith('String'):
        return ['t', 'data'], [t, msg.data]
    return None, None


def read_bag(path, use_header=False):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    data = {}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        tn = types[topic]
        if tn.endswith('TFMessage'):
            continue
        msg = deserialize_message(raw, get_message(tn))
        cols, row = rows_for(tn, msg, stamp(msg, t_ns * 1e-9, use_header))
        if cols is None:
            continue
        data.setdefault(topic, (cols, []))[1].append(row)
    return types, data


def interp(t_out, t, y):
    if len(t) < 2:
        return np.full_like(t_out, np.nan)
    t = np.asarray(t, dtype=float)
    order = np.argsort(t)
    return np.interp(t_out, t[order], np.asarray(y, dtype=float)[order], left=np.nan, right=np.nan)


def pick(data, suffix):
    """Topic /<ns><suffix> (exactly one namespace segment before the suffix)."""
    for topic in data:
        if re.fullmatch(r'/[^/]+' + re.escape(suffix), topic):
            return np.array([r for r in data[topic][1]], dtype=object), data[topic][0]
    return None, None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('--out')
    ap.add_argument('--rate', type=float, default=50.0)
    ap.add_argument('--wheel-radius', type=float, default=0.098)
    ap.add_argument('--track', type=float, default=0.37559 * 1.5)
    ap.add_argument('--header-stamps', action='store_true',
                    help='use the message header stamps instead of the bag receive time (only when every source uses the same '
                         'clock: not in the sim, where the tool stamps wall time and Gazebo sim time)')
    a = ap.parse_args(argv)
    out = a.out or os.path.join(a.bag, 'csv')
    os.makedirs(out, exist_ok=True)
    types, data = read_bag(a.bag, a.header_stamps)
    for topic, (cols, rows) in data.items():
        with open(os.path.join(out, topic.strip('/').replace('/', '__') + '.csv'), 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(cols)
            wr.writerows(rows)
        print(f'{topic}: {len(rows)} rows')

    cmd, _ = pick(data, '/cmd_vel')
    if cmd is None or not len(cmd):
        print('no /<ns>/cmd_vel in the bag: sysid.csv not written')
        return 1
    t0, t1 = float(cmd[0][0]), float(cmd[-1][0])
    tt = np.arange(t0, t1, 1.0 / a.rate)
    res = {'t': tt - t0, 'v_cmd': interp(tt, cmd[:, 0], cmd[:, 1]), 'w_cmd': interp(tt, cmd[:, 0], cmd[:, 2])}
    js, jcols = pick(data, '/platform/joint_states')
    if js is not None:
        idx = {c: i for i, c in enumerate(jcols)}
        wl = np.nanmean(np.stack([js[:, idx[f'{c}_vel']].astype(float) for c in LEFT]), axis=0)
        wr = np.nanmean(np.stack([js[:, idx[f'{c}_vel']].astype(float) for c in RIGHT]), axis=0)
        res['v_wheel'] = interp(tt, js[:, 0], a.wheel_radius * (wl + wr) / 2.0)
        res['w_wheel'] = interp(tt, js[:, 0], a.wheel_radius * (wr - wl) / a.track)
    imu, _ = pick(data, '/sensors/imu_0/data')
    if imu is not None:
        res['w_imu'] = interp(tt, imu[:, 0], imu[:, 3])
    odom, _ = pick(data, '/platform/odom')
    if odom is not None:
        res['v_odom'] = interp(tt, odom[:, 0], odom[:, 1])
        res['w_odom'] = interp(tt, odom[:, 0], odom[:, 3])
    cols = list(res)
    with open(os.path.join(out, 'sysid.csv'), 'w', newline='') as f:
        wr_ = csv.writer(f)
        wr_.writerow(cols)
        for i in range(len(tt)):
            wr_.writerow([f'{res[c][i]:.6g}' for c in cols])
    print(f'sysid.csv: {len(tt)} rows at {a.rate:.0f} Hz, columns {", ".join(cols)} -> {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
