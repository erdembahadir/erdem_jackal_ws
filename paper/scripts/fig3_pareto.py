#!/usr/bin/env python3
"""Fig. 3: belt-start peak against command noise (sim design sweep, PI / PID, Ms limits, a_max) with the hardware points; the sim noise model underestimates hardware command noise."""
import numpy as np
from figcommon import COL, MM, NAME, fl, plt, rd, save

S = rd('sim_pareto.csv'); R = rd('runs.csv')
fig, ax = plt.subplots(figsize=(90 * MM, 70 * MM))
for ctrl, mk in (('PI', 'o'), ('PID', 's')):
    rr = [r for r in S if r['controller'] == ctrl]
    ms = np.array([fl(r['Ms_limit']) for r in rr]); x = np.array([fl(r['cmd_v_std_mms']) for r in rr]); y = np.abs([fl(r['peak_mm_10']) for r in rr])
    sc = ax.scatter(x, y, c=ms, cmap='viridis', marker=mk, s=14, label=f'sim {ctrl} (colour: Ms limit)', vmin=1.4, vmax=2.0, edgecolors='k', linewidths=0.2)
for c in ('pidbase', 'pid', 'smc', 'adrc'):
    rr = [r for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    ax.scatter([fl(r['steady_vcmd_std_mms']) for r in rr], [abs(fl(r['bs_x_peak_mm'])) for r in rr], marker='x', color=COL[c], s=22, label=f'hardware {NAME[c]}')
ax.set_xscale('log'); ax.set_xlabel('steady v_cmd std [mm/s] (log)'); ax.set_ylabel('|belt-start x peak| [mm]')
cb = fig.colorbar(sc, ax=ax, pad=0.01); cb.set_label('Ms limit (sim)', fontsize=7)
hw = np.median([fl(r['steady_vcmd_std_mms']) for r in R if r['kind'] == 'protocol' and r['controller'] == 'pid'])
sim = [fl(r['cmd_v_std_mms']) for r in S if r['controller'] == 'PID' and r['a_max'] == '1.90' and r['Ms_limit'] == '1.455'][0]
fig.text(0.02, -0.06, f'sim noise caveat: hardware steady command std of the tuned PID is {hw / sim:.0f}x the sim value\n({hw:.1f} against {sim:.1f} mm/s): x positions of sim and hardware are not comparable', fontsize=5.5, color='0.3')
ax.legend(loc='upper right', fontsize=5.5, frameon=False)
save(fig, 'fig3_pareto')
