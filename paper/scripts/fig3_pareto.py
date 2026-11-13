#!/usr/bin/env python3
"""Fig. 3: belt-start peak against command noise. Three sources, one definition of the command noise (std of v_cmd in the 20 s before the first protocol step):
design sweep with the DESIGN noise model (pid_tuning_amax_table.csv), the same controllers with the REALISTIC noise model (robustness/noise_check.csv; lidar white noise 0.8 mm + 1.3 mm wander),
and the hardware protocol runs (1.0 km/h)."""
import numpy as np
from figcommon import COL, MM, NAME, fl, plt, rd, save

S = rd('sim_pareto.csv'); R = rd('runs.csv'); Z = rd('sim_noise_realistic.csv')
fig, ax = plt.subplots(figsize=(110 * MM, 72 * MM))
for ctrl, mk in (('PI', 'o'), ('PID', 's')):
    rr = [r for r in S if r['controller'] == ctrl]
    sc = ax.scatter([fl(r['cmd_v_std_mms']) for r in rr], np.abs([fl(r['peak_mm_10']) for r in rr]), c=[fl(r['Ms_limit']) for r in rr], cmap='viridis', marker=mk, s=14,
                    vmin=1.4, vmax=2.0, edgecolors='k', linewidths=0.2, label=f'sim {ctrl}, design noise (colour: Ms limit)')
zmap = {'robot PID (old limits)': ('#7f7f7f', 'baseline PID'), 'tuned PI Ms 1.455': ('#ff7f0e', 'tuned PI'), 'tuned PID Ms 1.455': ('#1f77b4', 'tuned PID')}
for r in Z:
    if r['controller'] in zmap:
        c, nm = zmap[r['controller']]
        ax.errorbar(fl(r['cmd_v_std_wc_mms']), abs(fl(r['peak_wc_mm'])), fmt='D', mfc='white', mec=c, ms=4, label=f'sim {nm}, realistic noise (worst lag)')
for c in ('pidbase', 'pid', 'smc', 'adrc'):
    rr = [r for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    ax.scatter([fl(r['vcmd_std_steady_mms']) for r in rr], [abs(fl(r['bs_x_peak_mm'])) for r in rr], marker='x', color=COL[c], s=22, label=f'hardware {NAME[c]}')
ax.set_xscale('log'); ax.set_xlabel('v_cmd std, 20 s before the first step [mm/s] (log)'); ax.set_ylabel('|belt-start x peak| [mm]')
cb = fig.colorbar(sc, ax=ax, pad=0.01); cb.set_label('Ms limit (design sweep)', fontsize=7)
tp = [r for r in Z if r['controller'] == 'tuned PID Ms 1.455'][0]
hw = np.median([fl(r['vcmd_std_steady_mms']) for r in R if r['kind'] == 'protocol' and r['controller'] == 'pid'])
dsg = [fl(r['cmd_v_std_mms']) for r in S if r['controller'] == 'PID' and r['a_max'] == '1.90' and r['Ms_limit'] == '1.455'][0]
fig.text(0.02, -0.10, f'Tuned PID command noise: hardware {hw:.1f} mm/s (median of the protocol runs); realistic-noise sim {fl(tp["cmd_v_std_wc_mms"]):.1f} (worst lag) / {fl(tp["cmd_v_std_nominal_mms"]):.1f} (nominal), '
         f'i.e. hardware = {hw / fl(tp["cmd_v_std_wc_mms"]):.1f}-{hw / fl(tp["cmd_v_std_nominal_mms"]):.1f}x;\ndesign-noise sim {dsg:.2f} (the sweep: hardware = {hw / dsg:.0f}x). Same window for all: std of v_cmd in the 20 s before the first step.',
         fontsize=5.3, color='0.3')
ax.legend(loc='upper left', bbox_to_anchor=(1.32, 1.0), fontsize=5.2, frameon=False)
from matplotlib.ticker import ScalarFormatter, NullFormatter
ax.xaxis.set_major_formatter(ScalarFormatter()); ax.xaxis.set_minor_formatter(NullFormatter()); ax.set_xticks([1, 2, 5, 10])
save(fig, 'fig3_pareto')
