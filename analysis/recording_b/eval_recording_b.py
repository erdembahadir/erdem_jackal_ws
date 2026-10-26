#!/usr/bin/env python3
"""Recording B evaluation (first real-robot accuracy result): lidar localizer + EKF offline on the recording with the robot
config (estimator_robot.launch.py), statistics per hold.

usage (PC, workspace sourced; runs in a private ROS domain, localhost only):
  python3 analysis/recording_b/eval_recording_b.py ~/erdem_jackal_data/bags/recording_b_<time> [--rate 1.0]
Output: analysis/recording_b/results/<bag>.md (+ .npz with the series) and the launch log.

The reference is captured (auto_capture_delay) 3 s into the 'static' hold, at the configured target x0 = (0.03, 0, 0):
the static mean is x0 by construction, the offsets and returns are measured relative to it.  Per hold (first
`--skip` s after the start event dropped): mean, std (noise), drift (linear trend over the hold), peak-to-peak.
"""
import argparse
import glob
import os
import re
import subprocess
import sys
import time

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

NS = 'j100_0948'
HERE = os.path.dirname(os.path.abspath(__file__))


def read(bag, topics):
    r = SequentialReader()
    r.open(StorageOptions(uri=bag), ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while r.has_next():
        t, data, tr = r.read_next()
        out[t].append((tr * 1e-9, deserialize_message(data, get_message(types[t]))))
    return out


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('--rate', default='1.0')
    ap.add_argument('--skip', type=float, default=1.0, help='seconds dropped after each start event')
    ap.add_argument('--capture-into-static', type=float, default=3.0)
    ap.add_argument('--out-dir', default=os.path.join(HERE, 'results'))
    a = ap.parse_args()
    bag = os.path.abspath(os.path.expanduser(a.bag)).rstrip('/')
    name = os.path.basename(bag)
    res_dir = os.path.expanduser(a.out_dir)
    os.makedirs(res_dir, exist_ok=True)

    # events and first scan (bag receive time = replay clock)
    ev = read(bag, [f'/{NS}/recording_b/event'])[f'/{NS}/recording_b/event']
    events = [(t, m.data) for t, m in ev]
    r = SequentialReader()
    r.open(StorageOptions(uri=bag), ConverterOptions('', ''))
    r.set_filter(StorageFilter(topics=[f'/{NS}/sensors/lidar3d_0/points']))
    t_first_scan = r.read_next()[2] * 1e-9
    del r
    holds = {}
    for t, text in events:
        phase, _, what = text.rpartition(',')
        holds.setdefault(phase, {})[what] = t
    print('events:', ', '.join(f'{p} {h["start"] - t_first_scan:.1f}..{h.get("end", float("nan")) - t_first_scan:.1f} s'
                               for p, h in holds.items()))
    delay = holds['static']['start'] - t_first_scan + a.capture_into_static

    # replay through the estimator (robot config), recording its outputs
    env = dict(os.environ, ROS_DOMAIN_ID='77', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('RMW_IMPLEMENTATION', None)
    env.pop('ZENOH_CONFIG_OVERRIDE', None)
    before = set(glob.glob(os.path.expanduser('~/erdem_jackal_data/bags/estimator_*')))
    log_path = os.path.join(res_dir, f'{name}_launch.log')
    ref = os.path.expanduser(f'~/erdem_jackal_data/estimator/{name}_ref.pcd')
    with open(log_path, 'w') as log:
        p = subprocess.Popen(['ros2', 'launch', 'erdem_treadmill_estimator', 'estimator_robot.launch.py', f'bag:={bag}',
                              f'rate:={a.rate}', f'auto_capture_delay:={delay:.1f}', 'record:=true', f'reference_file:={ref}'],
                             env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        dur = (events[-1][0] - t_first_scan) / float(a.rate) + 20
        print(f'replaying ({dur:.0f} s) ...', flush=True)
        t0 = time.time()
        while time.time() - t0 < dur:
            time.sleep(2)
            txt = open(log_path).read()
            if 'process has finished cleanly' in txt:     # the player (the recorder runs until the launch stops)
                break
        time.sleep(5)
        os.killpg(p.pid, 2)
        p.wait(60)
    out_bags = sorted(set(glob.glob(os.path.expanduser('~/erdem_jackal_data/bags/estimator_*'))) - before)
    out_bag = [b for b in out_bags if os.path.isdir(b)][-1]
    launch_txt = open(log_path).read()
    still = re.findall(r'(reference captured: [^\n]*|reference rejected: [^\n]*)', launch_txt)

    o = read(out_bag, ['/treadmill/lidar_pose', '/treadmill/estimate'])
    L = np.array([(stamp(m), m.x, m.y, m.yaw, m.valid, m.fitness, m.inlier_ratio, m.processing_ms)
                  for _, m in o['/treadmill/lidar_pose']])
    E = np.array([(stamp(m), m.x, m.y, m.yaw, m.valid, m.belt_speed) for _, m in o['/treadmill/estimate']])
    np.savez_compressed(os.path.join(res_dir, f'{name}.npz'), lidar=L, est=E, events=np.array(events, dtype=object))
    np.savetxt(os.path.join(res_dir, f'{name}_lidar_pose.csv'), L, delimiter=',', fmt='%.6f',
               header='stamp,x,y,yaw,valid,fitness,inlier_ratio,processing_ms', comments='')
    np.savetxt(os.path.join(res_dir, f'{name}_estimate.csv'), E, delimiter=',', fmt='%.6f',
               header='stamp,x,y,yaw,valid,belt_speed', comments='')
    with open(os.path.join(res_dir, f'{name}_events.csv'), 'w') as f:
        f.write('t,event\n' + ''.join(f'{t:.6f},{e}\n' for t, e in events))

    def stats(series, t0, t1, valid_col=4):
        s = series[(series[:, 0] >= t0) & (series[:, 0] <= t1) & (series[:, valid_col] > 0.5)]
        if len(s) < 10:
            return None
        out = {'n': len(s), 'valid_frac': len(s) / max(1, ((series[:, 0] >= t0) & (series[:, 0] <= t1)).sum())}
        for i, k, sc in ((1, 'x', 1e3), (2, 'y', 1e3), (3, 'yaw', np.degrees(1.0))):
            v = s[:, i] * sc
            tt = s[:, 0] - s[0, 0]
            slope = np.polyfit(tt, v, 1)[0]
            out[k] = (v.mean(), v.std(), slope * (tt[-1] - tt[0]), v.max() - v.min())
        return out

    lines = [f'# Recording B evaluation: {name}', '',
             f'Estimator: lidar_localizer + treadmill_ekf, config estimator.yaml + estimator_robot.yaml (source_voxel 0.02), '
             f'offline replay at rate {a.rate}, reference captured {a.capture_into_static:.0f} s into the static hold at the target '
             f'x0 = (0.030 m, 0, 0).  Holds: first {a.skip:.0f} s after the start event dropped.  x, y in mm, yaw in deg '
             f'(treadmill frame).  drift = linear trend over the hold, p2p = peak-to-peak.', '',
             'Capture: ' + ('; '.join(still) if still else 'no capture message in the launch log'), '']
    summary = {}
    for src, series, label in (('lidar', L, 'lidar_pose (per scan, valid only)'), ('ekf', E, 'EKF estimate (100 Hz, valid only)')):
        lines += [f'## {label}', '', '| hold | s | n | valid | x mean | x std | x drift | y mean | y std | y drift | yaw mean | yaw std | yaw drift |',
                  '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
        for ph, h in holds.items():
            if 'end' not in h:
                continue
            st = stats(series, h['start'] + a.skip, h['end'])
            summary[(src, ph)] = st
            if st is None:
                lines.append(f'| {ph} | {h["end"] - h["start"]:.0f} | - | - | | | | | | | | | |')
                continue
            lines.append(f'| {ph} | {h["end"] - h["start"]:.0f} | {st["n"]} | {100 * st["valid_frac"]:.0f} % | ' + ' | '.join(
                f'{st[k][0]:+.2f} | {st[k][1]:.2f} | {st[k][2]:+.2f}' if k != 'yaw' else f'{st[k][0]:+.3f} | {st[k][1]:.3f} | {st[k][2]:+.3f}'
                for k in ('x', 'y', 'yaw')) + ' |')
        lines.append('')
    # offsets and returns relative to the static hold
    lines += ['## Offsets and returns (relative to the static hold mean)', '',
              '| hold | nominal | lidar dx | lidar dy | lidar dyaw | EKF dx | EKF dy | EKF dyaw |', '|---|---|---|---|---|---|---|---|']
    nominal = {'offset_lateral_+0.02': 'y +20 mm', 'back_at_mark_1': '0', 'offset_longitudinal_+0.05': 'x +50 mm', 'back_at_mark_2': '0'}
    for ph, nom in nominal.items():
        cells = []
        for src in ('lidar', 'ekf'):
            s0, s1 = summary.get((src, 'static')), summary.get((src, ph))
            if s0 is None or s1 is None:
                cells += ['-', '-', '-']
                continue
            cells += [f'{s1["x"][0] - s0["x"][0]:+.1f} mm', f'{s1["y"][0] - s0["y"][0]:+.1f} mm', f'{s1["yaw"][0] - s0["yaw"][0]:+.3f} deg']
        lines.append(f'| {ph} | {nom} | ' + ' | '.join(cells) + ' |')
    lines += ['', f'Lidar registration: median {np.median(L[:, 7]):.1f} ms, p95 {np.percentile(L[:, 7], 95):.1f} ms (PC); '
              f'fitness median {np.median(L[L[:, 4] > 0.5, 5]):.4f}, inlier ratio median {np.median(L[L[:, 4] > 0.5, 6]):.3f}.',
              f'Estimator output bag: {out_bag}', '']
    md = os.path.join(res_dir, f'{name}.md')
    open(md, 'w').write('\n'.join(lines))
    print('\n'.join(lines))
    print(f'-> {md}')


if __name__ == '__main__':
    sys.exit(main())
