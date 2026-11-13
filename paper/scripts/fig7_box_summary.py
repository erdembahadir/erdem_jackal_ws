#!/usr/bin/env python3
"""Fig. 7: box hits by lateral-bandwidth group (13 Nov): w_cmd peak and yaw peak-to-peak per hit, faults marked; pidslow = tuned PID with ADRC's lateral bandwidth."""
import numpy as np
from figcommon import COL, MM, NAME, fl, plt, rd, save

H = [h for h in rd('box_hits.csv') if h['group'] in ('fast', 'slow')]
R = {r['label']: r for r in rd('runs.csv') if r['date'] == '2026-11-13'}
ORDER = [('pid', 'fast'), ('smc', 'fast'), ('adrc', 'slow'), ('pidslow', 'slow')]
fig, axs = plt.subplots(1, 3, figsize=(190 * MM, 58 * MM))
rng = np.random.default_rng(0)
for i, (c, g) in enumerate(ORDER):
    hh = [h for h in H if h['ctrl'] == c]
    xs = i + rng.uniform(-0.15, 0.15, len(hh))
    for ax, key in ((axs[0], 'w_pk'), (axs[1], 'yaw_p2p')):
        ys = [fl(h[key]) for h in hh]
        ax.scatter(xs, ys, color=COL[c], s=14, zorder=3)
        ax.scatter([x for x, h in zip(xs, hh) if h['fault_d'] in ('1', 'True')], [y for y, h in zip(ys, hh) if h['fault_d'] in ('1', 'True')], facecolors='none', edgecolors='k', s=40, lw=0.8, zorder=4)
    runs = sorted({h['run'] for h in hh})
    nf = sum(int(R[r]['box_fault_run']) for r in runs)
    axs[2].bar(i, nf / len(runs), color=COL[c]); axs[2].text(i, nf / len(runs) + 0.03, f'{nf}/{len(runs)} runs', ha='center', fontsize=6)
for ax, yl in zip(axs, ('w_cmd peak, 5 s after the hit [rad/s]', 'yaw peak-to-peak, 0.3-10 s [deg]', 'runs with a safety fault')):
    ax.set_xticks(range(len(ORDER))); ax.set_xticklabels([NAME[c] for c, _ in ORDER], rotation=20); ax.set_ylabel(yl)
    ax.axvspan(-0.5, 1.5, color='0.95', zorder=0); ax.text(0.5, 0.97, 'lateral-fast', transform=ax.get_xaxis_transform(), ha='center', fontsize=6, va='top')
    ax.text(2.5, 0.97, 'lateral-slow', transform=ax.get_xaxis_transform(), ha='center', fontsize=6, va='top')
axs[0].set_yscale('log'); axs[2].set_ylim(0, 1.15)
axs[0].text(0.02, 0.02, 'open circle: fault in the drop', transform=axs[0].transAxes, fontsize=6)
save(fig, 'fig7_box_summary')
