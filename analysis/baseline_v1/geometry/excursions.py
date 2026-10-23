#!/usr/bin/env python3
"""Forward (+x, toward the console) and rearward (-x) ground-truth excursion of the robot per scenario, from full-rate recordings.
usage: python3 excursions.py [DATA_DIR=~/erdem_jackal_data/baseline_v1/timing_fix] [ctrl=pid] [source=estimate] [x0=0] [JSON_DIR]
The csv x is the error to the setpoint (Gazebo pose in the treadmill frame minus the setpoint; v1 / v1.1: setpoint 0). The x0 argument is only the
(hypothetical) setpoint used for the margins; default = the setpoint of the recordings (x0 in the json, else 0), i.e. the recorded margins.
Margins (absolute x = x0 + x): front = hood - (x + L/2), rear = (x - L/2) - belt rear end, with the geometry of control.yaml (robot L = 0.508 m with
fenders, hood at +0.70, belt end at -0.70; yaw ignored: it adds at most (W/2) sin(yaw) = 4 mm at 1 deg).
'window' = the metric window (belt at its first speed + 3 s, as in the RMS), 'belt on' = everything from the belt start (includes the start-up)."""
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

T_BELT = 1.0                     # belt command time after the loop is closed (eval_stage3.T_BELT)
data = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/erdem_jackal_data/baseline_v1/timing_fix')
ctrl = sys.argv[2] if len(sys.argv) > 2 else 'pid'
src = sys.argv[3] if len(sys.argv) > 3 else 'estimate'
x0_arg = float(sys.argv[4]) if len(sys.argv) > 4 else None
HALF_L, HOOD, REAR = 0.254, 0.70, -0.70
ORDER = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'steady_belt0.3_inc6', 'steady_belt0.5_inc6',
         'steady_belt0.8_inc6', 'step_0.3_to_0.8', 'step_0.8_to_0.3', 'stop_0.8_to_0', 'push_longitudinal_belt0.5', 'push_lateral_belt0.5']
JSON_DIR = os.path.expanduser(sys.argv[5]) if len(sys.argv) > 5 else None
V0 = {'0.3': 0.3, '0.5': 0.5, '0.8': 0.8}
res = defaultdict(list)
for f in sorted(glob.glob(os.path.join(data, 'csv', f'*_{ctrl}_{src}_r?.csv'))):
    tag = os.path.basename(f)[:-4]
    scen = tag.split(f'_{ctrl}_')[0]
    d = np.loadtxt(f, delimiter=',', skiprows=1)
    t, x, y = d[:, 0], d[:, 1], d[:, 2]
    jf = os.path.join(JSON_DIR, 'csv', tag + '.json') if JSON_DIR else ''
    rec_x0 = json.load(open(jf)).get('x0', 0.0) if os.path.exists(jf) else 0.0
    v0 = 0.3 if scen.startswith(('steady_belt0.3', 'step_0.3')) else 0.5 if 'belt0.5' in scen else 0.8
    res[scen].append((x[t >= T_BELT + v0 / 0.5 + 3.0], x[t >= T_BELT], y[t >= T_BELT]))
x0 = x0_arg if x0_arg is not None else rec_x0
out = ['| scenario | n | max forward +x window [mm] | max rearward -x window [mm] | max forward belt on [mm] | max rearward belt on [mm] | max |y| belt on [mm] | min margin to hood [mm] | min margin to belt end [mm] |', '|---|---|---|---|---|---|---|---|---|']
worst = {'fw': (0, ''), 'rw': (0, '')}
for s in ORDER:
    r = res.get(s)
    if not r:
        continue
    fw_w = max(a[0].max() for a in r) * 1e3
    rw_w = max(-a[0].min() for a in r) * 1e3
    fw = max(a[1].max() for a in r) * 1e3
    rw = max(-a[1].min() for a in r) * 1e3
    ym = max(np.abs(a[2]).max() for a in r) * 1e3
    out.append(f'| {s} | {len(r)} | {fw_w:.0f} | {rw_w:.0f} | {fw:.0f} | {rw:.0f} | {ym:.1f} | {1e3 * (HOOD - HALF_L - x0 - fw / 1e3):.0f} | {1e3 * (x0 - HALF_L - REAR - rw / 1e3):.0f} |')
    if fw > worst['fw'][0]: worst['fw'] = (fw, s)
    if rw > worst['rw'][0]: worst['rw'] = (rw, s)
mh = [(HOOD - HALF_L - x0 - worst['fw'][0] / 1e3), (x0 - HALF_L - REAR - worst['rw'][0] / 1e3)]
out += ['', f"minimum margins over all scenarios at x0 = {x0:.3f}: hood {1e3 * mh[0]:.0f} mm, belt end {1e3 * mh[1]:.0f} mm"]
out += ['', f"worst forward (belt on): {worst['fw'][0]:.0f} mm in {worst['fw'][1]}; worst rearward (belt on): {worst['rw'][0]:.0f} mm in {worst['rw'][1]}"]
print('\n'.join(out))
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), f'excursions_{ctrl}_{src}.md'), 'w').write('\n'.join(out) + '\n')
