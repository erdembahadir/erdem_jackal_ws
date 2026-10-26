#!/usr/bin/env python3
"""Offline estimator evaluation: run the real lidar_localizer + treadmill_ekf nodes on a recorded bag (no Gazebo), faster than real time.

usage (workspace sourced):
  python3 replay_eval.py BAG [--out DIR] [--rate 2] [--variant NAME:key=val,key=val ...] [--ns j100_0000] [--real]
Variants are localizer parameter overrides (default set: plain 0.02 / 0.04 / 0.08 and dithered 0.04 / 0.08), e.g. `--variant my:source_voxel=0.03,icp_max_iterations=40`.
Per variant it starts the two nodes in a private ROS domain (use_sim_time, own reference file), plays the bag (/clock from the bag), calls the
reference capture when the bag's /eval/marker says `capture_start`, and writes <out>/<bag>/<variant>.npz with, per scan:
  lidar : scan stamp, x, y, yaw, valid, fitness, inlier_ratio, num_source, num_inliers, iterations, processing_ms (registration), latency_ms
          (receive -> publish incl. crop / voxel / covariances), ground truth x y yaw at the scan stamp (oracle_estimate; NaN for real bags),
          EKF estimate x y yaw valid at the scan stamp
  est   : the EKF estimate series (stamp, x, y, yaw, valid, belt_speed) with ground truth
  markers: (stamp, text)
Analyse with analyze_eval.py.  Real-robot bags (`--real`): no ground truth / markers needed; the reference is captured from the first N scans after
--capture-after seconds (robot at rest at the start of the recording), joint states topic platform/joint_states.
"""
import os
import sys

if 'RMW_IMPLEMENTATION' in os.environ or 'ZENOH_CONFIG_OVERRIDE' in os.environ:     # the replay runs in its own DDS domain: never on the robot's zenoh
    clean = {k: v for k, v in os.environ.items() if k not in ('RMW_IMPLEMENTATION', 'ZENOH_CONFIG_OVERRIDE')}
    os.execvpe(sys.executable, [sys.executable] + sys.argv, clean)
import argparse
import random
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from erdem_treadmill_msgs.msg import LidarPose, TreadmillEstimate

DEFAULT_VARIANTS = ['plain0.02:source_voxel=0.02', 'plain0.04:source_voxel=0.04', 'plain0.08:source_voxel=0.08',
                    'dither0.04:source_voxel=0.04,source_dither=true', 'dither0.08:source_voxel=0.08,source_dither=true']


def parse_variant(s):
    name, _, kv = s.partition(':')
    return name, [p.split('=', 1) for p in kv.split(',') if p]


def bag_counts(bag):
    from rosbag2_py import Info
    info = Info().read_metadata(bag, '')
    return {t.topic_metadata.name: t.message_count for t in info.topics_with_message_count}, info.duration.nanoseconds * 1e-9


class Collector(Node):

    def __init__(self, ns, real, capture_after):
        super().__init__('replay_collector', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.lidar, self.est, self.gt, self.markers = [], [], [], []
        qos = QoSProfile(depth=5000, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(LidarPose, '/treadmill/lidar_pose', self.on_lidar, qos)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self.on_est, qos)
        self.create_subscription(TreadmillEstimate, '/treadmill/oracle_estimate', self.on_gt, qos)
        self.create_subscription(String, '/eval/marker', self.on_marker, qos)
        self.cap = self.create_client(Trigger, '/lidar_localizer/capture_reference')
        self.real, self.capture_after, self.captured = real, capture_after, False
        self.t_first = None
        self.t_play0 = None
        self.cap_done = threading.Event()

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def start_capture(self):
        if self.captured:
            return
        self.captured = True
        threading.Thread(target=lambda: (self.cap.wait_for_service(30), self.cap.call(Trigger.Request()), self.cap_done.set()), daemon=True).start()

    def on_marker(self, m):
        t = self.get_clock().now().nanoseconds * 1e-9
        self.markers.append((t, m.data))
        if m.data == 'capture_start' and not self.real:
            self.start_capture()

    def on_gt(self, m):
        self.gt.append((self.stamp(m), m.x, m.y, m.yaw, m.belt_speed))

    def on_est(self, m):
        self.est.append((self.stamp(m), m.x, m.y, m.yaw, float(m.valid), m.belt_speed))

    def on_lidar(self, m):
        s = self.stamp(m)
        if self.real and self.t_first is None:
            self.t_first = s
        self.lidar.append((s, m.x, m.y, m.yaw, float(m.valid), m.fitness, m.inlier_ratio, m.num_source, m.num_inliers, m.iterations,
                           m.processing_ms, m.latency_ms))


def run_variant(bag, name, params, args, topics, nscans):
    domain = str(random.randint(100, 180))
    env = dict(os.environ, ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('RMW_IMPLEMENTATION', None)
    env.pop('ZENOH_CONFIG_OVERRIDE', None)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.pop('RMW_IMPLEMENTATION', None)
    cfg = os.path.join(get_package_share_directory('erdem_treadmill_estimator'), 'config', 'estimator.yaml')
    ref = os.path.expanduser(f'~/erdem_jackal_data/estimator_eval/replay_ref_{domain}.pcd')   # robot rule: no files outside ~/erdem_jackal_data
    os.makedirs(os.path.dirname(ref), exist_ok=True)
    joint = 'platform/joint_states' if args.real else 'platform/joint_states_noisy'
    common = ['--ros-args', '--params-file', cfg]
    if args.real:                                    # real robot topics / extrinsics / no tf (estimator_robot.yaml); -p below still win
        common += ['--params-file', cfg.replace('estimator.yaml', 'estimator_robot.yaml')]
    common += ['-p', 'use_sim_time:=true', '-p', f'robot_ns:={args.ns}']
    loc = ['ros2', 'run', 'erdem_treadmill_estimator', 'lidar_localizer'] + common + [
        '-p', f'reference_file:={ref}', '-p', 'scan_reliable:=true'] + sum((['-p', f'{k}:={v}'] for k, v in params), [])
    ekf = ['ros2', 'run', 'erdem_treadmill_estimator', 'treadmill_ekf'] + common + ['-p', f'joint_states_topic:={joint}']
    procs = [subprocess.Popen(c, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True) for c in (loc, ekf)]
    rclpy.init()
    col = Collector(args.ns, args.real, args.capture_after)
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(col)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(8)
    play = subprocess.Popen(['ros2', 'bag', 'play', bag, '--clock', '100', '--rate', str(args.rate), '--topics'] + topics, env=env,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    t0 = time.time()
    while play.poll() is None:
        now = col.get_clock().now().nanoseconds * 1e-9
        if args.real and not col.captured and now > 0:
            col.t_play0 = col.t_play0 or now
            if now - col.t_play0 >= args.capture_after:
                col.start_capture()                  # real bag: robot at rest at the start of the recording
        time.sleep(0.5)
        if time.time() - t0 > args.timeout:
            os.killpg(play.pid, signal.SIGKILL)
            break
    time.sleep(3)
    ex.shutdown()
    col.destroy_node()
    rclpy.shutdown()
    for p in procs:
        os.killpg(p.pid, signal.SIGINT)
    for p in procs:
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    if os.path.exists(ref):
        os.remove(ref)
    L, E, G = np.array(col.lidar), np.array(col.est), np.array(col.gt)
    if len(L) == 0:
        raise RuntimeError(f'{name}: no lidar poses (reference not captured?)')
    gt = np.full((len(L), 3), np.nan)
    if len(G):
        for k in range(3):
            gt[:, k] = np.interp(L[:, 0], G[:, 0], G[:, 1 + k])
    ekf_at = np.full((len(L), 4), np.nan)
    if len(E):
        for k in range(3):
            ekf_at[:, k] = np.interp(L[:, 0], E[:, 0], E[:, 1 + k])
        ekf_at[:, 3] = np.interp(L[:, 0], E[:, 0], E[:, 4])
    egt = np.full((len(E), 3), np.nan)
    if len(G) and len(E):
        for k in range(3):
            egt[:, k] = np.interp(E[:, 0], G[:, 0], G[:, 1 + k])
    return dict(lidar=L, gt_at_lidar=gt, ekf_at_lidar=ekf_at, est=E, gt_at_est=egt, gt=G, markers=np.array(col.markers, dtype=object)), len(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/estimator_eval'))
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--variant', nargs='*', default=DEFAULT_VARIANTS)
    ap.add_argument('--ns', default='j100_0000')
    ap.add_argument('--real', action='store_true', help='real-robot bag: no ground truth / markers; joint states platform/joint_states')
    ap.add_argument('--capture-after', type=float, default=3.0)
    ap.add_argument('--timeout', type=float, default=3600.0)
    ap.add_argument('--lidar-topic', default=None)
    ap.add_argument('--imu-topic', default=None)
    args = ap.parse_args()
    bag = os.path.abspath(os.path.expanduser(args.bag))
    counts, dur = bag_counts(bag)
    lidar = args.lidar_topic or f'/{args.ns}/sensors/lidar3d_0/points'
    imu = args.imu_topic or f'/{args.ns}/sensors/imu_0/data'
    joint = f'/{args.ns}/platform/joint_states' if args.real else f'/{args.ns}/platform/joint_states_noisy'
    topics = [lidar, imu, joint] + ([] if args.real else ['/treadmill/oracle_estimate', '/eval/marker'])
    nscans = counts.get(lidar, 0)
    print(f'bag {bag}: {dur:.0f} s, {nscans} scans; replay rate {args.rate}x', flush=True)
    out = os.path.join(os.path.expanduser(args.out), os.path.basename(bag.rstrip('/')))
    os.makedirs(out, exist_ok=True)
    for v in args.variant:
        name, params = parse_variant(v)
        t = time.time()
        res, n = run_variant(bag, name, params, args, topics, nscans)
        np.savez_compressed(os.path.join(out, name + '.npz'), params=np.array(params, dtype=object), nscans=nscans, **res)
        print(f'  {name:12s} {n} / {nscans} scans processed, {time.time() - t:.0f} s wall', flush=True)


if __name__ == '__main__':
    main()
