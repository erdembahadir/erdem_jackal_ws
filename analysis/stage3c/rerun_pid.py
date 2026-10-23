#!/usr/bin/env python3
"""Stage 3c part 4: PID on the estimate, all Stage 3 scenarios, 3 repeats, current controller (all hardening on).

usage (sim up with estimator:=true control:=true auto_capture:=false, workspace sourced): python3 analysis/stage3c/rerun_pid.py [--out DIR]
Writes <out>/E/csv/<tag>.json (+ csv, npz) per run; runs whose json exists are skipped.
"""
import argparse
import os
import sys

import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim import eval_stage3 as E  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fixed'))
ap.add_argument('--repeats', type=int, default=3)
a = ap.parse_args()
out = os.path.join(a.out, 'E')
rclpy.init()
r = Recorder3c()
r.set_bool_params('controller_node', {'hardening.freeze': True, 'hardening.conditional': True, 'hardening.bumpless': True})
for inc in (0.0, 6.0):
    todo = [(s, k) for s in E.SCENARIOS if s[3] == inc for k in range(1, a.repeats + 1)
            if not os.path.exists(os.path.join(out, 'csv', f'{s[0]}_pid_estimate_r{k}.json'))]
    if not todo:
        continue
    print(f'##### incline {inc} %: {len(todo)} runs', flush=True)
    r.teach(inc)
    for s, k in todo:
        print(f'=== {s[0]} rep {k}', flush=True)
        try:
            r.run(s, 'pid', 'estimate', k, out)
        except Exception as e:
            print('FAILED', type(e).__name__, e, flush=True)
            r.recording = False
r.call(r.sup_reset)
r.set_speed(0.0)
r.set_incline(0.0)
open(os.path.join(a.out, 'done'), 'w').write('ok\n')
os._exit(0)
