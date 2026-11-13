#!/usr/bin/env python3
"""Fig. 3 (double column): belt-start peak against command noise, one definition for all (std of v_cmd in the 20 s before the first protocol step).
Sources by marker: design sweep with the design noise model (pid_tuning_amax_table.csv; colour = Ms limit), the realistic noise model (robustness/noise_check.csv; lidar white
noise 0.8 mm + 1.3 mm wander; worst lag case), hardware protocol runs at 1.0 km/h. Controllers of the last two by colour."""
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.ticker import NullFormatter, ScalarFormatter
from figcommon import DOUBLE, SINGLE, COL, MM, NAME, fl, plt, rd, save

S = rd('sim_pareto.csv'); R = rd('runs.csv'); Z = rd('sim_noise_realistic.csv')
fig = plt.figure(figsize=(DOUBLE * MM, 85 * MM))
ax = fig.add_axes([0.08, 0.27, 0.50, 0.68]); cax = fig.add_axes([0.595, 0.27, 0.012, 0.68])
for ctrl, mk in (('PI', 'o'), ('PID', 's')):
    rr = [r for r in S if r['controller'] == ctrl]
    sc = ax.scatter([fl(r['cmd_v_std_mms']) for r in rr], np.abs([fl(r['peak_mm_10']) for r in rr]), c=[fl(r['Ms_limit']) for r in rr], cmap='viridis', marker=mk, s=22,
                    vmin=1.4, vmax=2.0, edgecolors='k', linewidths=0.3)
zmap = {'robot PID (old limits)': 'pidbase', 'tuned PI Ms 1.455': 'pi', 'tuned PID Ms 1.455': 'pid'}
for r in Z:
    if r['controller'] in zmap:
        c = zmap[r['controller']]
        ax.plot(fl(r['cmd_v_std_wc_mms']), abs(fl(r['peak_wc_mm'])), marker='D', mfc='white', mec=COL[c], mew=1.2, ms=6, ls='none')
for c in ('pidbase', 'pid', 'smc', 'adrc'):
    rr = [r for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    ax.scatter([fl(r['vcmd_std_steady_mms']) for r in rr], [abs(fl(r['bs_x_peak_mm'])) for r in rr], marker='x', color=COL[c], s=32, linewidths=1.3)
ax.set_xscale('log'); ax.set_xticks([1, 2, 5, 10]); ax.xaxis.set_major_formatter(ScalarFormatter()); ax.xaxis.set_minor_formatter(NullFormatter())
ax.set_xlabel('command noise: std of $v_{cmd}$, 20 s before the first step [mm/s]'); ax.set_ylabel('|belt-start x peak| [mm]')
cb = fig.colorbar(sc, cax=cax); cb.set_label('Ms limit (design sweep)'); cb.ax.tick_params(labelsize=7)
src = [Line2D([], [], marker='s', color='0.4', mfc='0.8', ls='none', ms=6, label='simulation, design noise model\n(tuning sweep; circle PI, square PID)'),
       Line2D([], [], marker='D', color='0.3', mfc='white', ls='none', ms=6, label='simulation, realistic noise model'),
       Line2D([], [], marker='x', color='0.2', ls='none', ms=7, mew=1.3, label='hardware, protocol runs (1.0 km/h)')]
ctl = [Line2D([], [], marker='o', color=COL[c], ls='none', ms=6, label=NAME[c]) for c in ('pid', 'pi', 'pidbase', 'smc', 'adrc')]
l1 = fig.legend(handles=src, title='source (marker)', loc='upper left', bbox_to_anchor=(0.68, 0.96), frameon=False)
fig.legend(handles=ctl, title='controller (colour)', loc='upper left', bbox_to_anchor=(0.68, 0.55), frameon=False)
tp = [r for r in Z if r['controller'] == 'tuned PID Ms 1.455'][0]
hw = np.median([fl(r['vcmd_std_steady_mms']) for r in R if r['kind'] == 'protocol' and r['controller'] == 'pid'])
dsg = [fl(r['cmd_v_std_mms']) for r in S if r['controller'] == 'PID' and r['a_max'] == '1.90' and r['Ms_limit'] == '1.455'][0]
fig.text(0.08, 0.03, f'Tuned PID: hardware {hw:.1f} mm/s (median of the protocol runs) = {hw / fl(tp["cmd_v_std_wc_mms"]):.1f}-{hw / fl(tp["cmd_v_std_nominal_mms"]):.1f} x the realistic-noise simulation '
         f'({fl(tp["cmd_v_std_wc_mms"]):.1f} worst lag / {fl(tp["cmd_v_std_nominal_mms"]):.1f} mm/s nominal)\nand {hw / dsg:.1f} x the design-noise simulation ({dsg:.2f} mm/s).', fontsize=7)
save(fig, 'fig3_pareto')
