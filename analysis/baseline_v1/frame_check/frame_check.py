#!/usr/bin/env python3
"""Where does x0 enter, and is the robot where we think it is?  Sim up (estimator + control, auto_capture false), workspace sourced.
usage: python3 frame_check.py [N=3] [--teach-first]
The controller must NOT run (pkill -x controller_node first): the robot is passive.
Per trial: teleport to x0 (belt stopped, flat) -> ground truth (robot model and base_link link) at 0 / 1 / 3 s -> capture reference -> ground truth
-> EKF reset -> estimate vs ground truth at 0 / 1 / 3 s.  All x in the treadmill frame, [mm]; x0 from the installed control.yaml."""
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', '..', 'stage3c'))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim.ground_truth import GroundTruth  # noqa: E402

N = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 3
rclpy.init()
r = Recorder3c()
with open(os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config', 'control.yaml')) as f:
    r.x0 = float(yaml.safe_load(f)['controller_node']['ros__parameters']['setpoint']['x'])
gt = GroundTruth(['j100_0000/robot', 'base_link'], keep=4000)
print(f'x0 = {r.x0} m   (ground-truth entities seen: {sorted(n for n in gt.names if gt.latest(n))})')


def g(name):
    s = gt.latest(name)
    return None if s is None else 1e3 * s[1][0]


def row(label):
    m, b = g('j100_0000/robot'), g('base_link')
    e = r.est_msg
    ex = 1e3 * e.x if e is not None and e.valid else None
    f = lambda v: '   -   ' if v is None else f'{v:8.1f}'
    print(f'  {label:34s} robot model {f(m)}  base_link {f(b)}  estimate {f(ex)}  (x0 = {1e3 * r.x0:.1f})', flush=True)


r.set_speed(0.0)
r.set_incline(0.0)
for k in range(N):
    print(f'--- trial {k + 1}')
    r.place(0.0)
    row('just after set_pose')
    for t in (0.5, 1.0, 3.0):
        r.wait_sim(t if t == 0.5 else (0.5 if t == 1.0 else 2.0))
        row(f'placed +{t} s')
    print('  teach:', r.call(r.capture, timeout=130).message)
    row('after reference capture')
    r.call(r.ekf_reset)
    row('EKF reset (latest message)')
    r.wait_valid_estimate()
    row('first valid estimate after reset')
    for t in (1.0, 3.0):
        r.wait_sim(1.0 if t == 1.0 else 2.0)
        row(f'+{t} s')
os._exit(0)
