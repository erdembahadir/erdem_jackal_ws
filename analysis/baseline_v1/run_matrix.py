#!/usr/bin/env python3
"""PID baseline v1: the Stage 3 matrix on the final environment (RTX 4070 rendering, scan QoS fix, dt fix, EKF validity fix).

usage (sim up with estimator:=true control:=true auto_capture:=false, workspace sourced):
  python3 analysis/baseline_v1/run_matrix.py [--out analysis/baseline_v1/matrix] [--data ~/erdem_jackal_data/baseline_v1/matrix]
         [--controllers ff_only pid] [--sources estimate oracle] [--only scenario ...] [--repeats 3]
Per-run metrics go to <out>/csv/<tag>.json (git); full-rate recordings to <data>/csv/ (not in git).  Runs whose json
exists are skipped, so an interrupted matrix resumes losing at most one run.  Order: repeat -> scenario -> source -> controller.
"""
import argparse
import os
import sys

import rclpy

# same isolation as the sim_mode alias and sim.launch.py; the runner must not talk to the real robot's zenoh / domain 0
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = '42'
if 'zenoh' in os.environ.get('RMW_IMPLEMENTATION', ''):
    sys.exit('run_matrix.py: RMW_IMPLEMENTATION is zenoh (real-robot env); run sim_mode first')

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(here), 'stage3c'))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim import eval_stage3 as E  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.join(here, 'matrix'))
ap.add_argument('--data', default=os.path.expanduser('~/erdem_jackal_data/baseline_v1/matrix'))
ap.add_argument('--controllers', nargs='*', default=['ff_only', 'pid'])
ap.add_argument('--sources', nargs='*', default=['estimate', 'oracle'])
ap.add_argument('--only', nargs='*')
ap.add_argument('--repeats', type=int, default=3)
a = ap.parse_args()
os.makedirs(os.path.join(a.out, 'csv'), exist_ok=True)
rclpy.init()
r = Recorder3c()
r.data_dir = a.data
r.set_bool_params('controller_node', {'hardening.freeze': True, 'hardening.conditional': True, 'hardening.bumpless': True})
for inc in (0.0, 6.0):
    todo = [(s, c, src, k) for k in range(1, a.repeats + 1) for s in E.SCENARIOS
            if s[3] == inc and (not a.only or s[0] in a.only)
            for src in a.sources for c in a.controllers
            if not os.path.exists(os.path.join(a.out, 'csv', f'{s[0]}_{c}_{src}_r{k}.json'))]
    if not todo:
        continue
    print(f'##### incline {inc} %: {len(todo)} runs', flush=True)
    try:
        r.teach(inc)
    except Exception as e:
        print('teach FAILED', e, flush=True)
        continue
    for s, c, src, k in todo:
        print(f'=== {s[0]} / {c} / {src} / rep {k}', flush=True)
        try:
            r.run(s, c, src, k, a.out)
        except Exception as e:
            print('FAILED', type(e).__name__, e, flush=True)
            r.recording = False
r.call(r.sup_reset)
r.set_speed(0.0)
r.set_incline(0.0)
open(os.path.join(a.out, 'done'), 'w').write('ok\n')
os._exit(0)
