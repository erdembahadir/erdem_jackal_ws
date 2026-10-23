#!/usr/bin/env python3
"""Stage 3c part 3: ablation of the controller hardening features, PID on the estimate.

  A none (= Stage 3 controller)   B freeze only   C conditional integration only   D bumpless re-entry only   E all (= Stage 3b)

usage (sim up with estimator:=true control:=true, workspace sourced): python3 analysis/stage3c/ablation.py [--out DIR] [--repeats 3]
Each finished run writes <out>/<variant>/csv/<tag>.json (+ csv / npz) at once; runs whose json exists are skipped.
Order: repeat -> scenario -> variant, so an interruption leaves complete variant sets for the finished repeats.
"""
import argparse
import os
import sys

import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim import eval_stage3 as E  # noqa: E402

VARIANTS = {
    'A': dict(freeze=False, conditional=False, bumpless=False),
    'B': dict(freeze=True, conditional=False, bumpless=False),
    'C': dict(freeze=False, conditional=True, bumpless=False),
    'D': dict(freeze=False, conditional=False, bumpless=True),
    'E': dict(freeze=True, conditional=True, bumpless=True),
}
SCEN = ['steady_belt0.3_inc0', 'steady_belt0.8_inc0', 'push_longitudinal_belt0.5', 'step_0.3_to_0.8', 'stop_0.8_to_0']

ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ablation'))
ap.add_argument('--repeats', type=int, default=3)
ap.add_argument('--variants', nargs='*', default=list(VARIANTS))
ap.add_argument('--scenarios', nargs='*', default=SCEN)
a = ap.parse_args()
rclpy.init()
r = Recorder3c()
byname = {s[0]: s for s in E.SCENARIOS}
todo = [(k, byname[n], v) for k in range(1, a.repeats + 1) for n in a.scenarios for v in a.variants
        if not os.path.exists(os.path.join(a.out, v, 'csv', f'{n}_pid_estimate_r{k}.json'))]
print(len(todo), 'runs to do', flush=True)
if todo:
    r.teach(0.0)
for k, s, v in todo:
    print(f'=== {v} {s[0]} rep {k}', flush=True)
    try:
        r.set_bool_params('controller_node', {f'hardening.{n}': b for n, b in VARIANTS[v].items()})
        r.run(s, 'pid', 'estimate', k, os.path.join(a.out, v))
    except Exception as e:
        print('FAILED', type(e).__name__, e, flush=True)
        r.recording = False
r.call(r.sup_reset)
r.set_speed(0.0)
open(os.path.join(a.out, 'done'), 'w').write('ok\n')
os._exit(0)
