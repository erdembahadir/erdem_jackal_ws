#!/usr/bin/env python3
"""Fig. D.1: state machine of the safety supervisor in fault_mode walk with the robot engaged (src/treadmill/erdem_treadmill_control/src/
safety_supervisor_node.cpp: cycle_locked, estop_locked, fault_cycle_locked). Symbols only; the values are in the caption (numbers.tex) and Table D.1.
Not drawn: waiting (before the loop is first closed), the teleop phases, the robot e-stop (zero output in every state)."""
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
from figcommon import DOUBLE, MM, plt, save

S = {'normal': (0.10, 0.52), 'hold': (0.33, 0.80), 'fault_track': (0.45, 0.20), 'fault_walk': (0.62, 0.80), 'fault_ramp': (0.88, 0.80),
     'fault_stopped': (0.88, 0.20)}
SUB = {'normal': 'controller\ncommand', 'hold': '$v=\\hat v_b$ (last),\n$\\omega$: heading hold', 'fault_track': 'controller command\n(or fallback law)',
       'fault_walk': '$v=\\hat v_b$ (last),\n$\\omega$: heading hold', 'fault_ramp': '$v\\to 0$ at $a_{ramp}$,\n$\\omega=0$', 'fault_stopped': '$v=0$'}
W, H = 0.18, 0.24

fig, ax = plt.subplots(figsize=(DOUBLE * MM, 62 * MM))
fig.subplots_adjust(0, 0, 1, 1)
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis('off')
for n, (x, y) in S.items():
    fc = '#e8f0f8' if n in ('normal', 'hold') else '#f8ece4'
    ax.add_patch(FancyBboxPatch((x - W / 2, y - H / 2), W, H, boxstyle='round,pad=0.0,rounding_size=0.02', fc=fc, ec='0.25', lw=0.7))
    ax.text(x, y + 0.065, n, ha='center', va='center', fontsize=8, family='monospace', weight='bold')
    ax.text(x, y - 0.03, SUB[n], ha='center', va='center', fontsize=7, linespacing=1.1)


def arrow(p0, p1, rad=0.0):
    ax.add_patch(FancyArrowPatch(p0, p1, connectionstyle=f'arc3,rad={rad}', arrowstyle='-|>', mutation_scale=8, lw=0.7, color='0.2', shrinkA=0, shrinkB=0))


def label(x, y, s, ha='center'):
    ax.text(x, y, s, fontsize=7, ha=ha, va='center', linespacing=1.1)


arrow((0.10, 0.64), (0.24, 0.82), rad=-0.25); label(0.11, 0.92, 'estimate invalid or\ncommand older than $t_{wd}$')
arrow((0.255, 0.68), (0.19, 0.50), rad=0.0); label(0.235, 0.58, 'both valid\nwithin $t_{hold}$', ha='left')
arrow((0.36, 0.68), (0.40, 0.32)); label(0.365, 0.45, '$>t_{hold}$, estimate valid\n(silent controller)', ha='right')
arrow((0.42, 0.80), (0.53, 0.80)); label(0.475, 0.93, '$>t_{hold}$,\nestimate invalid')
arrow((0.10, 0.40), (0.36, 0.18), rad=0.25); label(0.01, 0.14, 'position limit: footprint\nmargin $<d_{y,e}$ (side)\nor $<d_{x,e}$ (ends)', ha='left')
arrow((0.47, 0.32), (0.56, 0.68)); label(0.505, 0.52, 'estimate\nlost', ha='right')
arrow((0.64, 0.68), (0.53, 0.32)); label(0.61, 0.52, 'estimate valid\n(also from fault_ramp)', ha='left')
arrow((0.71, 0.80), (0.79, 0.80)); label(0.75, 0.93, '$t_{walk}$ after\nthe fault')
arrow((0.88, 0.68), (0.88, 0.32)); label(0.89, 0.50, '$v=0$', ha='left')
arrow((0.54, 0.20), (0.79, 0.20)); label(0.665, 0.10, 'belt seen stopped: $|\\hat v_b|$ and\n$|v_w|<v_{stop}$ for $t_{stop}$')
save(fig, 'figD_supervisor')
