#!/usr/bin/env python3
"""Fig. 8: lag sensitivity: (a) sim worst-case longitudinal Ms against added delay (tuned and robot PID, lag cases); (b) Gazebo belt-start peak at 0 and +100 ms estimate delay;
(c) hardware: belt-start peak against the lidar_pose age (13 Nov runs; the run at the far right is box25_smc_r4)."""
import numpy as np
from figcommon import COL, MM, NAME, fl, plt, rd, save

S = rd('sim_lag.csv'); G = rd('gz_delay.csv'); R = rd('runs.csv')
fig, axs = plt.subplots(1, 3, figsize=(190 * MM, 55 * MM))
for ctrl, ls in (('tuned', '-'), ('robot', '--')):
    for case, col in (('nominal', '0.2'), ('sysid_upper', 'C3')):
        rr = sorted([r for r in S if r['ctrl'] == ctrl and r['ff_tau'] == '0.3' and r['lag_case'] == case], key=lambda r: fl(r['delta']))
        if rr:
            axs[0].plot([1e3 * fl(r['delta']) for r in rr], [fl(r['Ms_long']) for r in rr], ls=ls, color=col, label=f'{ctrl} PID, {case}')
axs[0].set_xlabel('added delay [ms]'); axs[0].set_ylabel('longitudinal Ms (sim)'); axs[0].legend(frameon=False, fontsize=5.5); axs[0].set_ylim(1, 4)
for i, c in enumerate(('pid', 'smc', 'adrc')):
    for d, mk in (('0', 'o'), ('100', '^')):
        v = [abs(fl(r['bs_x_peak_mm'])) for r in G if r['controller'] == c and r['delay_ms'] == d]
        axs[1].scatter([i + (0.12 if d == '100' else -0.12)] * len(v), v, color=COL[c], marker=mk, s=16, label=f'+{d} ms' if i == 0 else None)
axs[1].set_xticks(range(3)); axs[1].set_xticklabels([NAME[c] for c in ('pid', 'smc', 'adrc')]); axs[1].set_ylabel('|belt-start x peak|, Gazebo [mm]'); axs[1].legend(frameon=False, fontsize=6)
for c in ('pid', 'smc', 'adrc', 'pidslow'):
    rr = [r for r in R if r['date'] == '2026-11-13' and r['controller'] == c and r['kind'] in ('box', 'fast', 'rand')]
    axs[2].scatter([fl(r['pose_age_med_ms']) for r in rr], [abs(fl(r['bs_x_peak_mm_ql'])) for r in rr], color=COL[c], s=14, label=NAME[c])
axs[2].set_xlabel('lidar_pose age, median [ms]'); axs[2].set_ylabel('|belt-start x peak|, hardware [mm]'); axs[2].legend(frameon=False, fontsize=5.5)
save(fig, 'fig8_lag')
