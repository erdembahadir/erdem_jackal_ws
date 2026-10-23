#!/usr/bin/env python3
"""Stage 3c part 1: one PID estimate run each of steady 0.3 flat, step 0.3->0.8, stop 0.8->0 with full-rate recording.

usage (sim up with estimator:=true control:=true, workspace sourced): python3 analysis/stage3c/diag_run.py [--out DIR]
Resumable: runs whose json exists are skipped.
"""
import argparse
import os
import sys

import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim import eval_stage3 as E  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'diag'))
ap.add_argument('--scenarios', nargs='*', default=['steady_belt0.3_inc0', 'step_0.3_to_0.8', 'stop_0.8_to_0'])
ap.add_argument('--rep', type=int, default=1)
a = ap.parse_args()
os.makedirs(os.path.join(a.out, 'csv'), exist_ok=True)
rclpy.init()
r = Recorder3c()
todo = [s for s in E.SCENARIOS if s[0] in a.scenarios
        and not os.path.exists(os.path.join(a.out, 'csv', f'{s[0]}_pid_estimate_r{a.rep}.json'))]
if todo:
    r.teach(0.0)
for s in todo:
    print('===', s[0], flush=True)
    try:
        r.run(s, 'pid', 'estimate', a.rep, a.out)
    except Exception as e:
        print('FAILED', type(e).__name__, e, flush=True)
        r.recording = False
r.call(r.sup_reset)
r.set_speed(0.0)
open(os.path.join(a.out, 'done'), 'w').write('ok\n')
os._exit(0)
