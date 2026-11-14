#!/usr/bin/env python3
"""Fig. D.1: state machine of the safety supervisor on the real treadmill (fault_mode walk, robot engaged), plain block-diagram style.
Source: src/treadmill/erdem_treadmill_control/src/safety_supervisor_node.cpp (cycle_locked, estop_locked, fault_cycle_locked, reset_locked).
The times and thresholds on the arrows are read from the configuration files and node defaults (as Table D.1). Safety-fault states: double border."""
import os

import yaml
from matplotlib.patches import Rectangle
from figcommon import DOUBLE, MM, WS, plt, save
import appendix_numbers as an

ctl = os.path.join(WS, 'src', 'treadmill', 'erdem_treadmill_control')
cs = yaml.safe_load(open(os.path.join(ctl, 'config', 'control.yaml')))['safety_supervisor']['ros__parameters']
rs = yaml.safe_load(open(os.path.join(ctl, 'config', 'control_robot.yaml')))['safety_supervisor']['ros__parameters']
node = os.path.join(ctl, 'src', 'safety_supervisor_node.cpp')
T_WD, T_HOLD, T_WALK = cs['watchdog'], cs['hold_time'], rs['fault_walk_time']
V_STOP, T_STOP = an.cpp_default(node, 'belt_stop_speed'), an.cpp_default(node, 'belt_stop_time')

W, H = 0.13, 0.12                        # state box size (axes fraction)
X = (0.075, 0.285, 0.495, 0.705, 0.915)
S = {'monitor': (X[0], 0.72), 'normal': (X[1], 0.72), 'hold': (X[2], 0.72), 'fault_walk': (X[3], 0.72), 'fault_ramp': (X[4], 0.72),
     'fault_track': (X[3], 0.25), 'fault_stopped': (X[4], 0.25)}
FAULT = ('fault_track', 'fault_walk', 'fault_ramp', 'fault_stopped')
K = dict(color='black', lw=0.7)

fig = plt.figure(figsize=(DOUBLE * MM, 64 * MM))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis('off')
for n, (x, y) in S.items():
    ax.add_patch(Rectangle((x - W / 2, y - H / 2), W, H, fill=False, ec='black', lw=0.8))
    if n in FAULT:
        ax.add_patch(Rectangle((x - W / 2 + 0.005, y - H / 2 + 0.016), W - 0.010, H - 0.032, fill=False, ec='black', lw=0.6))
    ax.text(x, y, n, ha='center', va='center', fontsize=8)
L, R_, T, B = (lambda n: S[n][0] - W / 2), (lambda n: S[n][0] + W / 2), (lambda n: S[n][1] + H / 2), (lambda n: S[n][1] - H / 2)


def path(pts, label=None, lxy=None, ha='center', va='bottom'):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, **K)
    ax.annotate('', xy=pts[-1], xytext=pts[-2], arrowprops=dict(arrowstyle='-|>', mutation_scale=7, lw=0.7, color='black', shrinkA=0, shrinkB=0))
    if label:
        ax.text(*lxy, label, fontsize=7, ha=ha, va=va, linespacing=1.05)


dy = 0.022
gap = lambda a, b: 0.5 * (R_(a) + L(b))
y0 = S['normal'][1]
path([(R_('monitor'), y0 + dy), (L('normal'), y0 + dy)], 'engaged,\ninputs\nvalid', (gap('monitor', 'normal'), y0 + dy + 0.012))
path([(L('normal'), y0 - dy), (R_('monitor'), y0 - dy)], 'dis-\nengaged', (gap('monitor', 'normal'), y0 - dy - 0.012), va='top')
path([(R_('normal'), y0 + dy), (L('hold'), y0 + dy)], f'estimate\ninvalid or\ncommand\n> {T_WD:.1f} s old', (gap('normal', 'hold'), y0 + dy + 0.012))
path([(L('hold'), y0 - dy), (R_('normal'), y0 - dy)], f'valid\nagain\n< {T_HOLD:.1f} s', (gap('normal', 'hold'), y0 - dy - 0.012), va='top')
path([(R_('hold'), y0), (L('fault_walk'), y0)], f'> {T_HOLD:.1f} s,\nestimate\ninvalid', (gap('hold', 'fault_walk'), y0 + 0.012))
path([(R_('fault_walk'), y0), (L('fault_ramp'), y0)], f'{T_WALK:.1f} s\nafter the\nfault', (gap('fault_walk', 'fault_ramp'), y0 + 0.012))
yt = S['fault_track'][1]
yh, yn = yt + 0.03, yt - 0.03
path([(S['hold'][0], B('hold')), (S['hold'][0], yh), (L('fault_track'), yh)], f'> {T_HOLD:.1f} s,\nestimate valid\n(controller\nsilent)',
     (S['hold'][0] + 0.01, 0.50), ha='left', va='center')
path([(S['normal'][0], B('normal')), (S['normal'][0], yn), (L('fault_track'), yn)], 'position limit\n(footprint\nmargin)', (S['normal'][0] + 0.01, 0.50), ha='left', va='center')
xa, xb = S['fault_walk'][0] - 0.022, S['fault_walk'][0] + 0.022
path([(xa, T('fault_track')), (xa, B('fault_walk'))], 'estimate\nlost', (xa - 0.008, 0.43), ha='right', va='center')
path([(xb, B('fault_walk')), (xb, T('fault_track'))], 'estimate\nvalid', (xb + 0.008, 0.43), ha='left', va='center')
path([(S['fault_ramp'][0], B('fault_ramp')), (S['fault_ramp'][0], T('fault_stopped'))], 'speed\nramped\nto zero', (S['fault_ramp'][0] + 0.008, 0.48), ha='left', va='center')
path([(R_('fault_track'), yt), (L('fault_stopped'), yt)], f'belt and\nwheels\n< {V_STOP:.2f} m/s\nfor {T_STOP:.1f} s', (gap('fault_track', 'fault_stopped'), yt + 0.012))
yr = 0.06
path([(S['fault_stopped'][0], B('fault_stopped')), (S['fault_stopped'][0], yr), (S['monitor'][0], yr), (S['monitor'][0], B('monitor'))],
     'operator reset (from any fault state)', (0.42, yr + 0.012))
save(fig, 'figD_supervisor')
