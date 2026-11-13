#!/usr/bin/env python3
"""Fig. 3 (double column): belt-start peak against command noise, one definition for all (std of v_cmd in the 20 s before the first protocol step).
Design sweeps at the common bound (worst-case longitudinal Ms 1.455, a_max 1.9, design noise model, peak at 1.0 km/h, slowest lag case; sim_sweeps_ms1455.csv): one curve per controller
(PID: lower envelope of the (r, Td) rays, all rays faint; PI: ray r; SMC: lambda_x; ADRC: wo/wc), the chosen design filled. PI/PID designs at a relaxed bound Ms 1.6-2.0 (sim_pareto.csv)
small grey, labelled. Realistic noise model (noise_check.csv + noise_check_smc_adrc.csv; worst lag case): open markers joined to the design point. Hardware protocol runs at 1.0 km/h: x."""
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.ticker import NullFormatter, ScalarFormatter
from figcommon import DOUBLE, COL, MM, MRK, NAME, fl, plt, rd, save

W = rd('sim_sweeps_ms1455.csv'); S = rd('sim_pareto.csv'); R = rd('runs.csv')
Z = rd('sim_noise_realistic.csv') + rd('sim_noise_realistic_smc_adrc.csv')
fig = plt.figure(figsize=(DOUBLE * MM, 88 * MM))
ax = fig.add_axes([0.075, 0.13, 0.58, 0.82])
chosen = {}
for c in ('pid', 'pi', 'smc', 'adrc'):
    rr = [r for r in W if r['controller'] == c]
    x = np.array([fl(r['cmd_v_std_mms']) for r in rr]); y = np.array([fl(r['peak_mm']) for r in rr])
    if c == 'pid':
        ax.scatter(x, y, marker=MRK[c], s=9, color=COL[c], alpha=0.3, edgecolors='none')
        o = np.argsort(x); fx, fy = [], []
        for i in o:                                   # lower envelope: designs not beaten in peak by a quieter one
            if not fy or y[i] < fy[-1]:
                fx.append(x[i]); fy.append(y[i])
        ax.plot(fx, fy, '-', color=COL[c], lw=1.1)
    else:
        o = np.argsort([fl(r['value']) for r in rr])
        ax.plot(x[o], y[o], '--' if c == 'pi' else '-', color=COL[c], lw=1.1, marker=MRK[c], ms=3, mew=0, zorder=4 if c == 'pi' else 3)
    k = [i for i, r in enumerate(rr) if r['chosen'] == '1'][0]
    chosen[c] = (x[k], y[k])
    ax.plot(x[k], y[k], marker=MRK[c], ms=6 if c == 'pi' else 8, color=COL[c], mec='k', mew=0.7, ls='none', zorder=6 if c == 'pi' else 5)
for r in S:                                           # relaxed bound: PI / PID designs at Ms 1.6-2.0 (a_max 1.9)
    if r['controller'] in ('PI', 'PID') and r['a_max'] == '1.90' and r['Ms_limit'] != '1.455':
        c = r['controller'].lower()
        ax.plot(fl(r['cmd_v_std_mms']), fl(r['peak_mm_10']), marker=MRK[c], ms=4.5, color='0.65', mec='0.35', mew=0.4, ls='none')
        if c == 'pi' and r['Ms_limit'] == '1.600':
            ax.annotate('PI, Ms 1.6', (fl(r['cmd_v_std_mms']), fl(r['peak_mm_10'])), xytext=(-6, 0), textcoords='offset points', fontsize=7, color='0.35', va='center', ha='right')
ax.annotate('PI / PID, Ms 1.8-2.0', (2.12, 49.5), xytext=(2.3, 41.5), fontsize=7, color='0.35', va='center', arrowprops=dict(arrowstyle='-', color='0.5', lw=0.5))
ax.annotate('SMC = PI\n(coincide)', (1.55, 70), xytext=(1.12, 80), fontsize=7, color='0.2', ha='center', arrowprops=dict(arrowstyle='-', color='0.5', lw=0.5))
zmap = {'robot PID (old limits)': 'pidbase', 'tuned PI Ms 1.455': 'pi', 'tuned PID Ms 1.455': 'pid', 'tuned SMC Ms 1.455': 'smc', 'tuned ADRC Ms 1.455': 'adrc'}
for r in Z:
    c = zmap.get(r['controller'])
    if c is None:
        continue
    zx, zy = fl(r['cmd_v_std_wc_mms']), abs(fl(r['peak_wc_mm']))
    if c in chosen:
        ax.plot([chosen[c][0], zx], [chosen[c][1], zy], ':', color=COL[c], lw=0.9)
    ax.plot(zx, zy, marker=MRK[c], mfc='white', mec=COL[c], mew=1.3, ms=7, ls='none', zorder=5)
for c in ('pidbase', 'pid', 'smc', 'adrc'):
    rr = [r for r in R if r['kind'] == 'protocol' and r['controller'] == c]
    ax.scatter([fl(r['vcmd_std_steady_mms']) for r in rr], [abs(fl(r['bs_x_peak_mm'])) for r in rr], marker='x', color=COL[c], s=32, linewidths=1.3, zorder=6)
ax.set_xscale('log'); ax.set_xticks([0.7, 1, 2, 5, 10]); ax.set_xlim(0.65, 12); ax.xaxis.set_major_formatter(ScalarFormatter()); ax.xaxis.set_minor_formatter(NullFormatter())
ax.set_ylim(38, 165); ax.set_xlabel('command noise: std of $v_{cmd}$, 20 s before the first step [mm/s]'); ax.set_ylabel('|belt-start x peak| [mm]')
ax.text(0.98, 0.98, 'curves: every design at the bound\nworst-case longitudinal Ms = 1.455\n(slowest lag case, $a_{max}$ 1.9 m/s$^2$)',
        transform=ax.transAxes, va='top', ha='right', fontsize=7, color='0.2')
src = [Line2D([], [], color='0.3', lw=1.1, marker='s', ms=3, mew=0, label='design sweep at Ms 1.455\n(design noise model)'),
       Line2D([], [], marker='s', color='0.3', mec='k', mew=0.7, ms=8, ls='none', label='chosen design'),
       Line2D([], [], marker='s', color='0.65', mec='0.35', mew=0.4, ms=4.5, ls='none', label='PI / PID, Ms bound 1.6-2.0'),
       Line2D([], [], marker='s', mfc='white', mec='0.3', mew=1.3, ms=7, ls=':', color='0.3', label='chosen design, realistic\nnoise model (worst lag)'),
       Line2D([], [], marker='x', color='0.2', ls='none', ms=7, mew=1.3, label='hardware, protocol runs\n(1.0 km/h)')]
ctl = [Line2D([], [], marker=MRK[c], color=COL[c], ls='none', ms=6, label=NAME[c]) for c in ('pid', 'pi', 'smc', 'adrc', 'pidbase')]
fig.legend(handles=src, title='source', loc='upper left', bbox_to_anchor=(0.67, 0.97), frameon=False)
fig.legend(handles=ctl, title='controller (colour, marker)', loc='upper left', bbox_to_anchor=(0.67, 0.40), frameon=False, ncol=2)
save(fig, 'fig3_pareto')
