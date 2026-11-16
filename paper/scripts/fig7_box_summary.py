#!/usr/bin/env python3
"""Fig. 7: box hits by fast / slow lateral tuning (13 Nov): (a) w_cmd peak and (b) yaw peak-to-peak per hit (open ring: fault in the drop; black +: the first impact of each run;
large diamond right of each group: run-level mean, one marker per run), (c) runs with a safety fault.
PID-slow = tuned PID with ADRC's slow lateral tuning (wn 0.226 rad/s, zeta 1)."""
import numpy as np
from figcommon import DOUBLE, SINGLE, COL, MM, MRK, NAME, fl, plt, rd, save

H = [h for h in rd('box_hits.csv') if h['group'] in ('fast', 'slow')]
R = {r['label']: r for r in rd('runs.csv') if r['date'] == '2026-11-13'}
ORDER = ['pid', 'smc', 'adrc', 'pidslow']
fig, axs = plt.subplots(1, 3, figsize=(DOUBLE * MM, 66 * MM), layout='constrained')
rng = np.random.default_rng(0)
for i, c in enumerate(ORDER):
    hh = [h for h in H if h['ctrl'] == c]
    xs = i + rng.uniform(-0.15, 0.15, len(hh))
    for ax, key in ((axs[0], 'w_pk'), (axs[1], 'yaw_p2p')):
        ys = np.array([fl(h[key]) for h in hh]); fa = np.array([h['fault_d'] in ('1', 'True') for h in hh])
        ax.scatter(xs, ys, color=COL[c], marker=MRK[c], s=26, zorder=3, edgecolors='none')
        ax.scatter(xs[fa], ys[fa], facecolors='none', edgecolors='k', s=80, lw=0.9, zorder=4)
    for ax, key in ((axs[0], 'w_pk'), (axs[1], 'yaw_p2p')):
        first = [h for h in hh if h['k'] == '1']
        ax.scatter([xs[hh.index(h)] for h in first], [fl(h[key]) for h in first], marker='+', color='k', s=30, lw=0.9, zorder=5)
        runs_ = sorted({h['run'] for h in hh})
        for j, r in enumerate(runs_):
            m = np.nanmean([fl(h[key]) for h in hh if h['run'] == r])
            ax.scatter([i + 0.30 + 0.06 * (j - (len(runs_) - 1) / 2)], [m], marker='D', facecolors=COL[c], edgecolors='k', s=30, lw=0.6, zorder=6)
    runs = sorted({h['run'] for h in hh})
    nf = sum(int(R[r]['box_fault_run']) for r in runs)
    axs[2].bar(i, nf / len(runs), color=COL[c], width=0.6); axs[2].text(i, nf / len(runs) + 0.03, f'{nf}/{len(runs)}', ha='center', fontsize=7)
for ax, t, yl in zip(axs, ('(a) yaw-rate command', '(b) yaw', '(c) safety faults'), ('$w_{cmd}$ peak, 5 s after the hit [rad/s]', 'yaw peak-to-peak, 0.3-10 s [deg]', 'fraction of runs with a fault')):
    ax.set_xticks(range(len(ORDER))); ax.set_xticklabels([NAME[c] for c in ORDER]); ax.set_ylabel(yl); ax.set_title(t)
    ax.axvspan(-0.5, 1.5, color='0.93', zorder=0)
    ax.set_xlim(-0.5, 3.5)
for ax in axs:
    ax.text(0.5, -0.27, 'fast lateral\ntuning', transform=ax.get_xaxis_transform(), ha='center', fontsize=7, color='0.35')
    ax.text(2.5, -0.27, 'slow lateral\ntuning', transform=ax.get_xaxis_transform(), ha='center', fontsize=7, color='0.35')
axs[0].set_yscale('log'); axs[2].set_ylim(0, 1.15)
from matplotlib.lines import Line2D  # noqa: E402
axs[1].legend(handles=[Line2D([], [], marker='o', mfc='none', mec='k', ls='none', ms=8, label='fault in the drop'),
                       Line2D([], [], marker='+', color='k', ls='none', ms=7, label='first impact of a run'),
                       Line2D([], [], marker='D', mfc='0.7', mec='k', ls='none', ms=5, label='run mean')], frameon=False, loc='upper right', fontsize=6.5)
save(fig, 'fig7_box_summary')
