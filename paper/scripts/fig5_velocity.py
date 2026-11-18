#!/usr/bin/env python3
"""Fig. 5: velocity disturbances: (a) belt-start peak at 1.0 km/h set (protocol runs) and 1.5 km/h set (measured 1.59 km/h); (b) random hand speed changes, one run per controller
(n = 1, exploratory; the speed profiles differ between the runs): x error (left axis) and console speed (grey, right axis) against time. Replaces the bar charts of the RMS and peak
(review round 18 Nov); the traces come from build_rand_traces.py (rand_traces.csv)."""
import numpy as np
from figcommon import DOUBLE, SINGLE, COL, MM, MRK, NAME, fl, plt, rd, save

R = rd('runs.csv')
T = rd('rand_traces.csv')
C = ['pid', 'smc', 'adrc']
fast_kmh = np.median([3.6 * fl(r['belt_speed_est_mps']) for r in R if r['kind'] == 'fast'])
fig = plt.figure(figsize=(DOUBLE * MM, 78 * MM), layout='constrained')
gs = fig.add_gridspec(3, 2, width_ratios=[1, 2.1])
ax0 = fig.add_subplot(gs[:, 0])
for i, c in enumerate(C):
    p = [abs(fl(r['bs_x_peak_mm'])) for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    f = [abs(fl(r['bs_x_peak_mm'])) for r in R if r['kind'] == 'fast' and r['controller'] == c]
    ax0.scatter([i - 0.13] * len(p), p, color=COL[c], marker=MRK[c], s=26, edgecolors='none')
    ax0.scatter([i + 0.13] * len(f), f, facecolors='white', edgecolors=COL[c], marker=MRK[c], s=30, linewidths=1.2)
from matplotlib.lines import Line2D  # noqa: E402
ax0.legend(handles=[Line2D([], [], marker='o', color='0.3', ls='none', label='1.0 km/h set (protocol)'),
                    Line2D([], [], marker='o', mfc='white', mec='0.3', ls='none', label=f'{fast_kmh:.2f} km/h (1.5 set)')], frameon=False, loc='upper left')
ax0.set_xticks(range(len(C))); ax0.set_xticklabels([NAME[c] for c in C]); ax0.set_ylabel('|x peak| [mm]'); ax0.set_title('(a) belt start')
ax0.set_ylim(0, ax0.get_ylim()[1] * 1.1)
lim = max(abs(fl(r['x_err_mm'])) for r in T) * 1.08
axs = []
for k, c in enumerate(C):
    ax = fig.add_subplot(gs[k, 1], sharex=axs[0] if axs else None); axs.append(ax)
    rr = [r for r in T if r['controller'] == c]
    t = np.array([fl(r['t_s']) for r in rr]); x = np.array([fl(r['x_err_mm']) for r in rr]); v = np.array([fl(r['console_kmh']) for r in rr])
    ax.plot(t, x, color=COL[c], lw=0.8); ax.axhline(0, color='0.6', lw=0.4)
    ax.set_ylim(-lim, lim); ax.set_ylabel('x error [mm]'); ax.text(0.01, 0.9, f'{NAME[c]}  (n = 1)', transform=ax.transAxes, va='top', color=COL[c], fontsize=7)
    a2 = ax.twinx(); a2.spines['right'].set_visible(True); a2.plot(t, v, color='0.45', lw=0.8, drawstyle='steps-post'); a2.set_ylim(0, 4); a2.set_ylabel('console [km/h]', color='0.35')
    a2.tick_params(axis='y', colors='0.35')
    if k < 2: plt.setp(ax.get_xticklabels(), visible=False)
axs[0].set_title('(b) random speed changes, n = 1 per controller, exploratory')
axs[2].set_xlabel('time from 5 s before the first speed change [s]')
save(fig, 'fig5_velocity')
