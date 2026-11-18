"""Shared loader for the lateral validation (13-14 Nov 2026): run bags from the robot copies on the PC, numpy arrays on the robot clock (s from the bag start)."""
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
NS = '/j100_0948'
BAGDIRS = [os.path.expanduser(f'~/erdem_jackal_data/{d}/bags') for d in ('robot_copy_20261111', 'robot_copy_20261113', 'robot_copy_20261118')]


def bag_of(label):
    c = [g for dd in BAGDIRS for g in sorted(glob.glob(f'{dd}/run_*_{label}')) if os.path.isfile(os.path.join(g, 'metadata.yaml'))]
    return c[-1] if c else None


def load(label):
    """Arrays: lid (t_stamp, x, y, yaw) [s, m, m, rad] with header stamps; est (t, x, y, yaw, vb); cmd (t, v, w) supervisor output; gyro (t, wz);
    dbg (t, mode, controller); ev [(t, text)] protocol / supervisor; belt (b0, b1) from FTMS."""
    import quicklook as q
    path = bag_of(label)
    d, cnt, t0, dur = q.read(path)
    T = lambda tp: np.array([t - t0 for t, _ in d[tp]])
    lp = d['/treadmill/lidar_pose']
    lid = np.array([(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec - t0, m.x, m.y, m.yaw) for _, m in lp if m.valid])
    lid_rx = np.array([t - t0 for t, m in lp if m.valid])
    es = d['/treadmill/estimate']
    est = np.array([(t - t0, m.x, m.y, m.yaw, m.belt_speed) for t, m in es])
    cm = d[f'{NS}/cmd_vel']
    cmd = np.array([(t - t0, m.twist.linear.x, m.twist.angular.z) for t, m in cm])
    im = d[f'{NS}/sensors/imu_0/data']
    gyro = np.array([(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec - t0, m.angular_velocity.z) for _, m in im])
    db = d['/treadmill/control_debug']
    dbg_t = T('/treadmill/control_debug'); mode = np.array([m.mode for _, m in db]); ctrl = np.array([m.controller for _, m in db])
    st = [(t - t0, m.speed) for t, m in d['/treadmill/state']]
    on = [t for t, v in st if v > 0.05]
    if not on:                                       # no FTMS state recorded: belt run from the belt-speed estimate (0.5 s mean > 0.1 m/s)
        vb = np.array([m.belt_speed for _, m in es]); te = np.array([t - t0 for t, _ in es])
        sm = np.convolve(vb, np.ones(25) / 25, 'same')
        on = list(te[sm > 0.1])
    pev = [(t - t0, m.data) for t, m in d['/treadmill/protocol_event']] if '/treadmill/protocol_event' in d else []
    sev = [(t - t0, m.data) for t, m in d['/treadmill/supervisor_event']]
    return {'label': label, 'path': path, 't0': t0, 'lid': lid, 'lid_rx': lid_rx, 'est': est, 'cmd': cmd, 'gyro': gyro, 'dbg_t': dbg_t, 'mode': mode, 'ctrl': ctrl,
            'belt': (on[0], on[-1]) if on else None, 'pev': pev, 'sev': sev}
