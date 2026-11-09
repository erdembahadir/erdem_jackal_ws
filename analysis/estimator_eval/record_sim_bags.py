#!/usr/bin/env python3
"""Record sim bags for the offline estimator evaluation (replay_eval.py): raw lidar, IMU, wheel joint states, ground truth, markers.

usage (workspace sourced, no sim running; the script starts and stops its own sim):
  python3 analysis/estimator_eval/record_sim_bags.py [--out ~/erdem_jackal_data/sim_bags] [--only sweep run_steady run_step]

  sweep       controller off, belt stopped, flat.  Reference captured at x0 (marker capture_start / capture_end), then the robot is teleported to
              x = x0-0.10 .. x0+0.10 in 5 mm steps (y = 0) and y = -0.03 .. +0.03 in 5 mm steps (x = x0), ~3 s each (marker "pose x y").
  run_steady  closed loop PID on the estimate, steady 0.5 m/s flat (runner scenario), recorded from before the reference capture.
  run_step    same, step 0.3 -> 0.8 m/s.
Topics: /clock, lidar points, imu, platform/joint_states(_noisy), /treadmill/oracle_estimate (ground truth pose + belt speed), /treadmill/state,
/treadmill/estimate and /treadmill/lidar_pose (the online result, for reference), cmd_vel, /eval/marker.  Bag times are sim times (--use-sim-time).
"""
import argparse
import os
import signal
import subprocess
import sys
import time

from erdem_treadmill_tools.sim_env import require_sim_env

require_sim_env('record_sim_bags.py')   # checked on the shell as started, before this script sets its own sim variables
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', 'baseline_v1'))
sys.path.insert(0, os.path.join(here, '..', 'stage3c'))
from sim_session import env, start_sim, stop_sim  # noqa: E402

NS = 'j100_0000'
TOPICS = ['/clock', f'/{NS}/sensors/lidar3d_0/points', f'/{NS}/sensors/imu_0/data', f'/{NS}/platform/joint_states',
          f'/{NS}/platform/joint_states_noisy', '/treadmill/oracle_estimate', '/treadmill/state', '/treadmill/estimate', '/treadmill/lidar_pose',
          f'/{NS}/cmd_vel', '/eval/marker']
ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/sim_bags'))
ap.add_argument('--only', nargs='*', default=['sweep', 'run_steady', 'run_step'])
ap.add_argument('--dwell', type=float, default=3.0, help='sim seconds per sweep pose')
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

if len(a.only) > 1:                                        # one process (and one rclpy context) per sim session
    for ph in a.only:
        rc = subprocess.run([sys.executable, __file__, '--out', a.out, '--only', ph, '--dwell', str(a.dwell)]).returncode
        if rc:
            raise SystemExit(f'{ph} failed ({rc})')
    raise SystemExit(0)
os.environ.update(env)                                     # sim_mode environment for this process too
import rclpy  # noqa: E402,F811
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim import eval_stage3 as E  # noqa: E402
from erdem_treadmill_sim.verify import ROBOT, set_pose  # noqa: E402



def record(name):
    path = os.path.join(a.out, name)
    if os.path.exists(path):
        raise SystemExit(f'{path} exists')
    p = subprocess.Popen(['ros2', 'bag', 'record', '--use-sim-time', '-o', path, '--max-cache-size', '500000000', '--topics'] + TOPICS, env=env,
                         stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    time.sleep(4)
    return p


def stop_record(p):
    os.killpg(p.pid, signal.SIGINT)
    p.wait(timeout=60)


def make_recorder():
    rclpy.init()
    r = Recorder3c()
    with open(os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config', 'control.yaml')) as f:
        r.x0 = float(yaml.safe_load(f)['controller_node']['ros__parameters']['setpoint']['x'])
    pub = r.create_publisher(String, '/eval/marker', 10)
    time.sleep(1.0)
    return r, pub


def main():
    r = pub = None

    def marker(text):
        pub.publish(String(data=text))
        time.sleep(0.05)

    def capture_at_x0():
        r.call(r.sup_reset)
        r.set_speed(0.0)
        r.set_incline(0.0)
        r.place(0.0)
        r.wait_sim(3.0)
        marker('capture_start')
        print('  capture:', r.call(r.capture, timeout=130).message, flush=True)
        marker('capture_end')

    if 'sweep' in a.only:
        sim = start_sim(os.path.join(a.out, 'sim_sweep.log'))
        r, pub = make_recorder()
        subprocess.run(['pkill', '-x', 'controller_node'], check=False)       # passive robot: the teleports must not be fought by the controller
        time.sleep(2)
        bag = record('sweep')
        capture_at_x0()
        r.call(r.ekf_reset)
        r.wait_valid_estimate()
        r.wait_sim(1.0)
        poses = [(r.x0 + i * 0.005, 0.0) for i in range(-20, 21)] + [(r.x0, j * 0.005) for j in range(-6, 7)]
        for k, (x, y) in enumerate(poses):
            marker(f'pose {x:.4f} {y:.4f}')
            set_pose(ROBOT, x, y, 0.16 + 0.09, 0.0, 0.0)
            r.wait_sim(a.dwell)
        marker('end')
        stop_record(bag)
        stop_sim(sim)
        print('sweep done:', len(poses), 'poses', flush=True)

    for name, scen_name in (('run_steady', 'steady_belt0.5_inc0'), ('run_step', 'step_0.3_to_0.8')):
        if name not in a.only:
            continue
        sim = start_sim(os.path.join(a.out, f'sim_{name}.log'))
        r, pub = make_recorder()
        bag = record(name)
        r.call(r.sup_reset)
        capture_at_x0()
        scen = [s for s in E.SCENARIOS if s[0] == scen_name][0]
        r.run(scen, 'pid', 'estimate', 1, os.path.join(a.out, name + '_metrics'))
        marker('end')
        stop_record(bag)
        stop_sim(sim)
        print(name, 'done', flush=True)
    os._exit(0)


main()
