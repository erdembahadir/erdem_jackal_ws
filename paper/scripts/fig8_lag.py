#!/usr/bin/env python3
"""Fig. 8: lag sensitivity: (a) simulated worst-case longitudinal Ms against added delay (tuned and robot PID; nominal and slowest sysid lag case); (b) Gazebo belt-start peak at 0 and
+100 ms injected estimate delay; (c) hardware (13 Nov): belt-start peak against the measured lidar_pose age (the run at the far right is box25_smc_r4)."""
from matplotlib.lines import Line2D
from figcommon import DOUBLE, SINGLE, COL, MM, MRK, NAME, fl, plt, rd, save

S = rd('sim_lag.csv'); G = rd('gz_delay.csv'); R = rd('runs.csv')
fig, axs = plt.subplots(1, 3, figsize=(DOUBLE * MM, 72 * MM), layout='constrained')
for ctrl, ls in (('tuned', '-'), ('robot', '--')):
    for case, col in (('nominal', '0.2'), ('sysid_upper', '#d62728')):
        rr = sorted([r for r in S if r['ctrl'] == ctrl and r['ff_tau'] == '0.3' and r['lag_case'] == case], key=lambda r: fl(r['delta']))
        if rr:
            axs[0].plot([1e3 * fl(r['delta']) for r in rr], [fl(r['Ms_long']) for r in rr], ls=ls, color=col, label=f'{"tuned" if ctrl == "tuned" else "baseline"} PID, {"nominal" if case == "nominal" else "slowest"} lag')
axs[0].set_xlabel('added delay [ms]'); axs[0].set_ylabel('longitudinal Ms (simulation)'); axs[0].set_ylim(1, 4); axs[0].legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.22), ncol=2, handlelength=1.6, columnspacing=0.8); axs[0].set_title('(a) simulation')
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
