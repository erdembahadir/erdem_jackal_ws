#!/usr/bin/env python3
"""Fig. 8: lag sensitivity: (a) simulated worst-case longitudinal Ms against added delay (tuned PID, SMC, ADRC, baseline PID; nominal and slowest sysid lag case; unstable points not drawn); (b) Gazebo belt-start peak at 0 and
+100 ms injected estimate delay; (c) hardware (13 Nov): belt-start peak against the measured lidar_pose age (the run at the far right is box25_smc_r4)."""
import numpy as np
from matplotlib.lines import Line2D
from figcommon import DOUBLE, SINGLE, COL, MM, MRK, NAME, fl, plt, rd, save

S = rd('sim_lag.csv'); G = rd('gz_delay.csv'); R = rd('runs.csv')
fig, axs = plt.subplots(1, 3, figsize=(DOUBLE * MM, 72 * MM), layout='constrained')
L = S + [dict(r, ff_tau='0.3') for r in rd('sim_lag_smc_adrc.csv')]
key = {'tuned': 'pid', 'robot': 'pidbase', 'smc': 'smc', 'adrc': 'adrc'}
for ctrl in ('robot', 'tuned', 'smc', 'adrc'):
    for case, ls in (('nominal', '-'), ('sysid_upper', '--')):
        rr = sorted([r for r in L if r['ctrl'] == ctrl and r['ff_tau'] == '0.3' and r['lag_case'] == case], key=lambda r: fl(r['delta']))
        x = [1e3 * fl(r['delta']) for r in rr]; y = [fl(r['Ms_long']) if r['stable'] == '1' else np.nan for r in rr]   # unstable: not drawn
        axs[0].plot(x, y, ls=ls, color=COL[key[ctrl]], lw=1.1)
axs[0].legend(handles=[Line2D([], [], color=COL[key[c]], lw=1.1, label=NAME[key[c]]) for c in ('tuned', 'smc', 'adrc', 'robot')]
              + [Line2D([], [], color='0.3', ls='-', label='nominal lag'), Line2D([], [], color='0.3', ls='--', label='slowest lag')],
              frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.22), ncol=2, handlelength=1.6, columnspacing=0.8)
axs[0].set_xlabel('added delay [ms]'); axs[0].set_ylabel('longitudinal Ms (simulation)'); axs[0].set_ylim(1, 4); axs[0].axhline(1.455, color='0.5', lw=0.6, ls=':'); axs[0].set_title('(a) simulation')
for i, c in enumerate(('pid', 'smc', 'adrc')):
    for d, off, fill in (('0', -0.13, True), ('100', 0.13, False)):
        v = [abs(fl(r['bs_x_peak_mm'])) for r in G if r['controller'] == c and r['delay_ms'] == d]
        axs[1].scatter([i + off] * len(v), v, marker=MRK[c], s=30, facecolors=COL[c] if fill else 'white', edgecolors=COL[c], linewidths=1.2)
axs[1].set_xticks(range(3)); axs[1].set_xticklabels([NAME[c] for c in ('pid', 'smc', 'adrc')]); axs[1].set_ylabel('|belt-start x peak| [mm]'); axs[1].set_title('(b) Gazebo')
axs[1].legend(handles=[Line2D([], [], marker='o', color='0.3', ls='none', label='+0 ms'), Line2D([], [], marker='o', mfc='white', mec='0.3', ls='none', label='+100 ms')], frameon=False, loc='upper left')
for c in ('pid', 'smc', 'adrc', 'pidslow'):
    rr = [r for r in R if r['date'] == '2026-11-13' and r['controller'] == c and r['kind'] in ('box', 'fast', 'rand')]
    axs[2].scatter([fl(r['pose_age_med_ms']) for r in rr], [abs(fl(r['bs_x_peak_mm_ql'])) for r in rr], color=COL[c], marker=MRK[c], s=26, label=NAME[c], edgecolors='none')
axs[2].set_xlabel('lidar_pose age, median [ms]'); axs[2].set_ylabel('|belt-start x peak| [mm]'); axs[2].legend(frameon=False, loc='upper right'); axs[2].set_title('(c) hardware, 13 Nov')
save(fig, 'fig8_lag')
