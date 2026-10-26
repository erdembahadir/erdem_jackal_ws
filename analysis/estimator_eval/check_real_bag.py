#!/usr/bin/env python3
"""Format / frame / timing check of a real XT32 recording against the robot estimator config (no validity: the robot may move).

usage (workspace sourced; on the robot right after the build, or on the PC):
  python3 analysis/estimator_eval/check_real_bag.py BAG [--ns j100_0948] [--scans 50] [--no-replay]

Checks, from the bag only:
  * cloud: PointCloud2 fields (x y z float32 needed; ring / timestamp / intensity reported), point count (~128000 expected),
    height x width, is_dense, frame_id, offered QoS of the recorder's publisher, rate
  * header stamp vs bag receive time (cloud and IMU), IMU rate, IMU stamps around each scan stamp
  * tf_static: base_link -> <cloud frame> compared with laser_x/y/z/yaw of config/estimator_robot.yaml
  * joint_states: wheel joint names of the EKF config present
Then (unless --no-replay) replays the bag through lidar_localizer + treadmill_ekf with replay_eval.py, stillness check
lifted (the robot moves in the recording), and prints the registration / latency times per scan.
"""
import argparse
import math
import os
import subprocess
import sys

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, Info, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

PF_TYPES = {1: 'int8', 2: 'uint8', 3: 'int16', 4: 'uint16', 5: 'int32', 6: 'uint32', 7: 'float32', 8: 'float64'}
NO_STILL = 'fmt:still_max_translation=100.0,still_max_yaw=10.0,still_max_gyro=100.0,still_max_accel_dev=100.0'


def stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read(bag, topics, limits):
    """{topic: [(t_receive, msg)]}, at most limits[topic] messages each."""
    r = SequentialReader()
    r.open(StorageOptions(uri=bag), ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in topics if t in types]
    r.set_filter(StorageFilter(topics=want))
    out = {t: [] for t in want}
    while r.has_next() and any(len(out[t]) < limits[t] for t in want):
        t, data, tr = r.read_next()
        if len(out[t]) < limits[t]:
            out[t].append((tr * 1e-9, deserialize_message(data, get_message(types[t]))))
    return out, types


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('--ns', default='j100_0948')
    ap.add_argument('--scans', type=int, default=50)
    ap.add_argument('--no-replay', action='store_true')
    a = ap.parse_args()
    bag = os.path.abspath(os.path.expanduser(a.bag))
    share = get_package_share_directory('erdem_treadmill_estimator')
    cfg = {}
    for f in ('estimator.yaml', 'estimator_robot.yaml'):
        for node, v in yaml.safe_load(open(os.path.join(share, 'config', f))).items():
            cfg.setdefault(node, {}).update(v['ros__parameters'])
    L, E = cfg['lidar_localizer'], cfg['treadmill_ekf']
    T = lambda rel: f'/{a.ns}/{rel}'
    cloud_t, imu_t, js_t = T(L['scan_topic']), T(L['imu_topic']), T(E['joint_states_topic'])
    problems = []

    info = Info().read_metadata(bag, '')
    meta = {m.topic_metadata.name: m for m in info.topics_with_message_count}
    qos_rel = {}                                     # rosbag2_py's QoS binding has no getters: read metadata.yaml
    for e in yaml.safe_load(open(os.path.join(bag, 'metadata.yaml')))['rosbag2_bagfile_information']['topics_with_message_count']:
        q = e['topic_metadata'].get('offered_qos_profiles') or []
        q = yaml.safe_load(q) if isinstance(q, str) else q
        qos_rel[e['topic_metadata']['name']] = sorted({str(p.get('reliability')) for p in q or []})
    print(f'bag {bag}: {info.duration.total_seconds() if hasattr(info.duration, "total_seconds") else info.duration.nanoseconds * 1e-9:.1f} s')
    for t in (cloud_t, imu_t, js_t, T('tf'), T('tf_static')):
        if t not in meta:
            problems.append(f'topic missing: {t}')
            print(f'  MISSING {t}')
        else:
            m = meta[t]
            print(f'  {t}: {m.message_count} msgs, {m.topic_metadata.type}, offered reliability {qos_rel.get(t, "?")}')
    if cloud_t not in meta:
        print('\n'.join(['PROBLEMS:'] + problems))
        return 1

    msgs, _ = read(bag, [cloud_t, imu_t, js_t, T('tf_static')],
                   {cloud_t: a.scans, imu_t: 50 * a.scans, js_t: 20, T('tf_static'): 20})
    clouds = msgs[cloud_t]
    c0 = clouds[0][1]
    fields = {f.name: (PF_TYPES.get(f.datatype, f.datatype), f.offset, f.count) for f in c0.fields}
    print(f'\ncloud: frame_id "{c0.header.frame_id}", {c0.height} x {c0.width} = {c0.height * c0.width} points, point_step {c0.point_step}, '
          f'is_dense {c0.is_dense}, big_endian {c0.is_bigendian}')
    print('  fields: ' + ', '.join(f'{k} {v[0]}@{v[1]}' for k, v in fields.items()))
    for k in 'xyz':
        if fields.get(k, (None,))[0] != 'float32':
            problems.append(f'cloud field {k} is not float32 (the localizer reads x y z as float32)')
    for k in ('ring', 'intensity', 'timestamp'):
        if k not in fields:
            print(f'  note: no "{k}" field (not used by the localizer)')
    counts = [m.height * m.width for _, m in clouds]
    finite = []
    for _, m in clouds[:5]:
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)
        xyz = np.stack([arr[:, fields[k][1]:fields[k][1] + 4].copy().view('<f4').ravel() for k in 'xyz'], axis=1)
        finite.append(int(np.isfinite(xyz).all(axis=1).sum()))
    print(f'  points per scan: min {min(counts)} max {max(counts)} (expected ~128000); finite in the first scans: {finite}')
    if abs(np.median(counts) - 128000) > 10000:
        problems.append(f'point count {np.median(counts):.0f}, expected ~128000')
    if 'timestamp' in fields and fields['timestamp'][0] == 'float64':
        arr = np.frombuffer(c0.data, dtype=np.uint8).reshape(-1, c0.point_step)
        ts = arr[:, fields['timestamp'][1]:fields['timestamp'][1] + 8].copy().view('<f8').ravel()
        ts = ts[np.isfinite(ts) & (ts > 0)]
        if ts.size:
            print(f'  per-point timestamp: {ts.min() - stamp(c0.header):+.4f} .. {ts.max() - stamp(c0.header):+.4f} s from the header stamp')
    st = np.array([stamp(m.header) for _, m in clouds])
    rt = np.array([t for t, _ in clouds])
    d = np.diff(st)
    print(f'  rate {1 / np.median(d):.2f} Hz (stamp gaps {d.min():.3f} .. {d.max():.3f} s); '
          f'receive - stamp {1e3 * np.median(rt - st):.1f} ms median ({1e3 * (rt - st).min():.1f} .. {1e3 * (rt - st).max():.1f})')
    if len({m.header.frame_id for _, m in clouds}) > 1:
        problems.append('cloud frame_id changes between scans')
    if np.any(d <= 0):
        problems.append('cloud stamps not strictly increasing')

    imu = msgs.get(imu_t, [])
    if imu:
        si = np.array([stamp(m.header) for _, m in imu])
        ri = np.array([t for t, _ in imu])
        g = np.median([math.sqrt(m.linear_acceleration.x ** 2 + m.linear_acceleration.y ** 2 + m.linear_acceleration.z ** 2) for _, m in imu])
        print(f'\nimu: frame_id "{imu[0][1].header.frame_id}", rate {1 / np.median(np.diff(si)):.1f} Hz, |a| median {g:.2f} m/s^2, '
              f'receive - stamp {1e3 * np.median(ri - si):.1f} ms median')
        inside = [(si.min() <= s <= si.max()) for s in st]
        near = [np.min(np.abs(si - s)) for s in st if si.min() <= s <= si.max()]
        print(f'  scan stamps inside the IMU stamp range: {sum(inside)}/{len(st)}; nearest IMU sample {1e3 * np.median(near):.1f} ms median'
              if near else '  no scan stamp inside the IMU stamp range')
        if not near or np.median(near) > 0.05:
            problems.append('IMU and lidar stamps do not overlap (different clocks?)')
        # same clock: the scans lie inside the IMU stamp range (the medians of the two series are not comparable: the
        # IMU is read over a longer window than the first --scans scans)
        if sum(inside) < 0.9 * len(st):
            problems.append(f'only {sum(inside)}/{len(st)} scan stamps inside the IMU stamp range (different clocks?)')
    js = msgs.get(js_t, [])
    if js:
        names = set(js[0][1].name)
        need = set(E['left_wheel_joints']) | set(E['right_wheel_joints'])
        print(f'\njoint_states: {sorted(names)}')
        if not need <= names:
            problems.append(f'wheel joints missing from joint_states: {sorted(need - names)}')

    edges = {}
    for _, m in msgs.get(T('tf_static'), []):
        for tr in m.transforms:
            M = np.eye(4)
            M[:3, :3] = quat_mat(tr.transform.rotation)
            M[:3, 3] = [tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z]
            edges[tr.child_frame_id] = (tr.header.frame_id, M)
    frame, M = c0.header.frame_id, np.eye(4)
    while frame in edges and frame != 'base_link':
        parent, P = edges[frame]
        M, frame = P @ M, parent
    if frame == 'base_link':
        yaw = math.atan2(M[1, 0], M[0, 0])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, M[2, 2]))))
        want = np.array([L['laser_x'], L['laser_y'], L['laser_z']])
        print(f'\ntf_static base_link -> {c0.header.frame_id}: xyz {np.round(M[:3, 3], 4).tolist()}, yaw {yaw:.5f} rad, tilt {tilt:.2f} deg; '
              f'config xyz {want.tolist()}, yaw {L["laser_yaw"]}')
        if np.linalg.norm(M[:3, 3] - want) > 0.005 or abs(math.remainder(yaw - L['laser_yaw'], 2 * math.pi)) > 0.005 or tilt > 0.5:
            problems.append('lidar extrinsics in tf_static differ from estimator_robot.yaml (laser_x/y/z/yaw)')
    else:
        print(f'\ntf_static: no chain base_link -> "{c0.header.frame_id}" in the first tf_static messages (extrinsics not checked)')

    status = 0
    if not a.no_replay:
        out = os.path.expanduser('~/erdem_jackal_data/estimator_eval/format_check')
        here = os.path.dirname(os.path.abspath(__file__))
        print('\nreplay through lidar_localizer + treadmill_ekf (stillness check lifted; validity not judged) ...', flush=True)
        r = subprocess.run([sys.executable, os.path.join(here, 'replay_eval.py'), bag, '--real', '--ns', a.ns, '--out', out,
                            '--variant', NO_STILL, '--rate', '1'])
        npz = os.path.join(out, os.path.basename(bag.rstrip('/')), 'fmt.npz')
        if r.returncode != 0 or not os.path.exists(npz):
            problems.append('replay failed (see its output above)')
        else:
            z = np.load(npz)
            lid = z['lidar']
            pm, lm, ns = lid[:, 10], lid[:, 11], lid[:, 7]
            print(f'  {len(lid)} scans registered, valid {int(lid[:, 4].sum())}; source points after crop/voxel: median {np.median(ns):.0f}')
            print(f'  registration ms: median {np.median(pm):.1f}, p95 {np.percentile(pm, 95):.1f}, max {pm.max():.1f}; '
                  f'receive -> publish ms: median {np.median(lm):.1f}, p95 {np.percentile(lm, 95):.1f}')
    print('\n' + ('PROBLEMS:\n  ' + '\n  '.join(problems) if problems else 'format / frame / timing: no problems found'))
    return 1 if problems else status


if __name__ == '__main__':
    sys.exit(main())
