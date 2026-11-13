#!/usr/bin/env python3
"""Fig. 5: velocity-disturbance summary: belt-start peak at 1.0 km/h (protocol runs) and 1.5 km/h (fast15), and random speed changes (x error RMS and peak)."""
import numpy as np
from figcommon import COL, MM, NAME, fl, plt, rd, save

R = rd('runs.csv')
C = ['pid', 'smc', 'adrc']
fig, axs = plt.subplots(1, 3, figsize=(190 * MM, 55 * MM)); fig.subplots_adjust(wspace=0.35)
for i, c in enumerate(C):
    p = [abs(fl(r['bs_x_peak_mm'])) for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    f = [abs(fl(r['bs_x_peak_mm'])) for r in R if r['kind'] == 'fast' and r['controller'] == c]
    axs[0].scatter([i - 0.12] * len(p), p, color=COL[c], s=14, label='1.0 km/h' if i == 0 else None); axs[0].scatter([i + 0.12] * len(f), f, color=COL[c], marker='^', s=18, label='1.5 km/h' if i == 0 else None)
    rn = [r for r in R if r['kind'] == 'rand' and r['controller'] == c and r['label'].endswith('_r1')]
    for r in rn:
        axs[1].bar(i, fl(r['rand_x_rms_mm']), color=COL[c]); axs[2].bar(i, abs(fl(r['rand_x_peak_mm'])), color=COL[c])
        axs[2].text(i, abs(fl(r['rand_x_peak_mm'])) + 2, f"{fl(r['rand_kmh_min']):.1f}-{fl(r['rand_kmh_max']):.1f} km/h", ha='center', fontsize=5.5)
for ax, t, yl in zip(axs, ('(a) belt start', '(b) random speed changes', '(c) random speed changes'), ('|x peak| [mm]', 'x error RMS [mm]', '|x peak| [mm]')):
    ax.set_xticks(range(len(C))); ax.set_xticklabels([NAME[c] for c in C]); ax.set_ylabel(yl); ax.set_title(t)
axs[0].legend(frameon=False, fontsize=6)
save(fig, 'fig5_velocity')
