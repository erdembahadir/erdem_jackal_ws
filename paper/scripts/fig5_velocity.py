#!/usr/bin/env python3
"""Fig. 5: velocity disturbances: (a) belt-start peak at 1.0 km/h set (protocol runs) and 1.5 km/h set (estimated 1.59 km/h); (b, c) random hand speed changes, all three compared over the same range
(the part of the speed-change window with the console target <= 2.5 km/h); SMC's part above 2.5 km/h (target up to 3.6 km/h) shown separately, hatched."""
import numpy as np
from figcommon import DOUBLE, SINGLE, COL, MM, MRK, NAME, fl, plt, rd, save

R = rd('runs.csv')
C = ['pid', 'smc', 'adrc']
fast_kmh = np.median([3.6 * fl(r['belt_speed_est_mps']) for r in R if r['kind'] == 'fast'])
fig, axs = plt.subplots(1, 3, figsize=(DOUBLE * MM, 62 * MM), layout='constrained')
for i, c in enumerate(C):
    p = [abs(fl(r['bs_x_peak_mm'])) for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    f = [abs(fl(r['bs_x_peak_mm'])) for r in R if r['kind'] == 'fast' and r['controller'] == c]
    axs[0].scatter([i - 0.13] * len(p), p, color=COL[c], marker=MRK[c], s=26, edgecolors='none')
    axs[0].scatter([i + 0.13] * len(f), f, facecolors='white', edgecolors=COL[c], marker=MRK[c], s=30, linewidths=1.2)
    r0 = [r for r in R if r['kind'] == 'rand' and r['controller'] == c and r['label'].endswith('_r1')][0]
    axs[1].bar(i - 0.18, fl(r0['rand_le25_x_rms_mm']), width=0.36, color=COL[c]); axs[2].bar(i - 0.18, abs(fl(r0['rand_le25_x_peak_mm'])), width=0.36, color=COL[c])
    if np.isfinite(fl(r0.get('rand_gt25_x_rms_mm'))):
        axs[1].bar(i + 0.18, fl(r0['rand_gt25_x_rms_mm']), width=0.36, color='white', edgecolor=COL[c], hatch='////')
        axs[2].bar(i + 0.18, abs(fl(r0['rand_gt25_x_peak_mm'])), width=0.36, color='white', edgecolor=COL[c], hatch='////')
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
axs[0].legend(handles=[Line2D([], [], marker='o', color='0.3', ls='none', label='1.0 km/h set (protocol)'),
                       Line2D([], [], marker='o', mfc='white', mec='0.3', ls='none', label=f'{fast_kmh:.2f} km/h (1.5 set)')], frameon=False, loc='upper left')
axs[1].legend(handles=[Patch(color='0.5', label='target <= 2.5 km/h'), Patch(facecolor='white', edgecolor='0.3', hatch='////', label='SMC, target > 2.5 km/h')], frameon=False, loc='upper left')
for ax, t, yl in zip(axs, ('(a) belt start', '(b) random speed changes', '(c) random speed changes'), ('|x peak| [mm]', 'x error RMS [mm]', '|x peak| [mm]')):
    ax.set_xticks(range(len(C))); ax.set_xticklabels([NAME[c] for c in C]); ax.set_ylabel(yl); ax.set_title(t)
axs[1].set_ylim(0, axs[1].get_ylim()[1] * 1.25); axs[2].set_ylim(0, axs[2].get_ylim()[1] * 1.1)
save(fig, 'fig5_velocity')
