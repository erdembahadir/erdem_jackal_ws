#!/usr/bin/env python3
"""Fig. F.1: EKF belt-speed estimate v_b_hat around the belt start in every protocol run (a, console 1.0 km/h) and faster run (b, 1.5 km/h), time from the
belt start (first estimate >= VB_DETECT after engage), coloured by controller (vb_beltstart.csv, build_dataset.run_extras). There is no ground truth of the
belt speed; the figure shows how repeatable the disturbance seen by the controllers was."""
import collections

import numpy as np
from figcommon import COL, DOUBLE, MM, NAME, fl, plt, rd, save

T = rd('vb_beltstart.csv')
D = collections.defaultdict(list)
for r in T:
    D[(r['kind'], r['controller'], r['label'])].append((fl(r['t_s']), fl(r['vb_mps'])))
fig, axs = plt.subplots(1, 2, figsize=(DOUBLE * MM, 52 * MM), layout='constrained', sharey=False)
seen = set()
for (kind, c, lab), v in sorted(D.items()):
    a = np.array(v)
    ax = axs[0] if kind == 'protocol' else axs[1]
    ax.plot(a[:, 0], 3.6 * a[:, 1], color=COL[c], lw=0.7, alpha=0.9, label=NAME[c] if (kind, c) not in seen else None)
    seen.add((kind, c))
for ax, t in zip(axs, ('(a) protocol runs, console 1.0 km/h', '(b) faster belt start, console 1.5 km/h')):
    ax.set_title(t, loc='left'); ax.set_xlabel('time from the belt start [s]'); ax.set_ylabel(r'$\hat v_b$ [km/h]')
    ax.axvline(0, color='0.6', lw=0.5)
    ax.legend(frameon=False, loc='lower right')
save(fig, 'figF_vb')
