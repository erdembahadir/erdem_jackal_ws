#!/usr/bin/env python3
"""Open-loop yaw-rate plant from the 26 Oct floor steps (belt stopped, +-0.3 / +-0.6 rad/s), same fit as the closed-loop plant
(analysis/lateral/lateral_excitation.py: gyro z = k * lag(w_cmd(t - T), tau) + b). Writes paper/data/yaw_openloop.csv. Needs ROS (rosbag2)."""
import csv, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, '..', 'analysis', 'lateral'))
import lateral_excitation as le
BAG = os.path.expanduser('~/erdem_jackal_data/bags/sysid_angular_steps_20261026_161224')
o = le.open_loop_fit(*le.read_open_loop_bag(BAG))
g = o['gyro']; amps = sorted({round(abs(s[2]), 2) for s in o['steps']})
row = {'recording': os.path.basename(BAG), 'n_steps': len(o['steps']), 'amps_rad_s': ' '.join(f'{a:.1f}' for a in amps),
       'hold_s': min(s[1] for s in o['steps']), 'k': g['k'], 'T': g['T'], 'tau': g['tau'], 'r2': g['r2'],
       'gain_step_min': min(o['gain_per_step']), 'gain_step_max': max(o['gain_per_step'])}
with open(os.path.join(ROOT, 'data', 'yaw_openloop.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(row)); w.writeheader(); w.writerow(row)
print(row, o['steps'])
