#!/usr/bin/env python3
"""Free travel, worst excursions and the maximin setpoint x0.  usage: python3 setpoint_x0.py  -> setpoint_x0.md
Worst excursions (PID estimate, belt on, v1.1 runs, setpoint 0): excursions.py output.  Geometry: treadmill.yaml + Jackal J100 (0.508 m with fenders)."""
import os
import re
import subprocess
import sys
import yaml

here = os.path.dirname(os.path.abspath(__file__))
tm = yaml.safe_load(open(os.path.join(here, '..', '..', '..', 'src', 'treadmill', 'erdem_treadmill_description', 'config', 'treadmill.yaml')))['treadmill']
half_belt = tm['belt']['length']['value'] / 2
hood_len = tm['motor_hood']['length']['value']
HALF_L = 0.508 / 2
txt = subprocess.run([sys.executable, os.path.join(here, 'excursions.py')], capture_output=True, text=True).stdout
fw, rw = [float(v) / 1e3 for v in re.search(r'worst forward \(belt on\): (\d+) mm .*?worst rearward \(belt on\): (\d+) mm', txt.replace('\n', ' ')).groups()]
free = half_belt - HALF_L
out = [f'Belt {2 * half_belt:.2f} m long (rear end x = {-half_belt:+.2f}, front edge x = {half_belt:+.2f}), motor hood {hood_len:.2f} m directly in front of the belt '
       f'(its rear face at x = {half_belt:+.2f} is the first obstacle in front; uprights at x = 1.00 and the console are behind it). Robot {2 * HALF_L:.3f} m long with fenders, base_link at its centre.',
       f'Free travel of base_link: rear x >= {-half_belt + HALF_L:+.3f}, front x <= {half_belt - HALF_L:+.3f} (+-{free:.3f} m about the belt centre).', '',
       f'Worst excursions of the PID estimate (v1.1, belt on, ground truth): forward +{1e3 * fw:.0f} mm, rearward -{1e3 * rw:.0f} mm.', '',
       '| x0 [m] | margin to hood at worst forward [mm] | margin to belt end at worst rearward [mm] | min [mm] | hood clearance >= 100 mm |', '|---|---|---|---|---|']
best = None
for i in range(-10, 41):
    x0 = i / 100
    mf, mr = free - x0 - fw, free + x0 - rw
    if best is None or min(mf, mr) > best[0]:
        best = (min(mf, mr), x0)
    if x0 in (-0.05, 0.0, 0.02, 0.03, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30):
        out.append(f'| {x0:+.2f} | {1e3 * mf:.0f} | {1e3 * mr:.0f} | {1e3 * min(mf, mr):.0f} | {"yes" if mf >= 0.1 else "no"} |')
out += ['', f'Maximin: margins are equal at x0 = (rw - fw)/2 = {(rw - fw) / 2:+.3f} m (grid optimum {best[1]:+.2f} m, min margin {1e3 * best[0]:.0f} mm). '
        f'The 10 cm hood rule only limits x0 <= {free - fw - 0.10:+.3f} m. Proposal: x0 = +0.03 m.']
open(os.path.join(here, 'setpoint_x0.md'), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
