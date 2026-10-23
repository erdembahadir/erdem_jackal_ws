#!/usr/bin/env python3
"""PID baseline v1 reports.  usage: python3 analysis/baseline_v1/report.py [step1|full|v1.1|v1.2]

step1: PID on the estimate after the EKF validity change vs the Stage 3c fixed numbers -> step1_vs_3c.md
full : whole matrix (FF_ONLY / PID x estimate / oracle) -> runs.csv, baseline_table.md, estimation_cost.md, baseline_plots.pdf
v1.1 / v1.2: same as full on the node-clock build (timing_fix/csv) / the final build (v1.2/csv) -> runs_<v>.csv, baseline_table_<v>.md, estimation_cost_<v>.md, baseline_plots_<v>.pdf
Cells: mean +- std (population) over the repeats; json = per-run metrics in matrix/csv, full-rate data in ~/erdem_jackal_data/baseline_v1.
"""
import csv
import glob
import json
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

here = os.path.dirname(os.path.abspath(__file__))
mode = sys.argv[1] if len(sys.argv) > 1 else 'full'
sub, sfx = {'v1.1': ('timing_fix', '_v1.1'), 'v1.2': ('v1.2', '_v1.2')}.get(mode, ('matrix', ''))
runs = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(here, sub, 'csv', '*.json')))]
ORDER = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'steady_belt0.3_inc6', 'steady_belt0.5_inc6',
         'steady_belt0.8_inc6', 'step_0.3_to_0.8', 'step_0.8_to_0.3', 'stop_0.8_to_0', 'push_longitudinal_belt0.5', 'push_lateral_belt0.5']


def grp(rows, *keys):
    g = defaultdict(list)
    for r in rows:
        g[tuple(r[k] for k in keys)].append(r)
    return g


def vals(rs, k):
    return np.array([float(r[k]) for r in rs if k in r and r[k] is not None and float(r[k]) == float(r[k])])


def ms(rs, k, f='{:.1f}'):
    a = vals(rs, k)
    return (f + ' ± ' + f).format(a.mean(), a.std()) if len(a) else '-'


def tot(rs, k):
    return int(sum(float(r.get(k, 0) or 0) for r in rs))


if mode == 'step1':
    c = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(here, '..', 'stage3c', 'fixed', 'E', 'csv', '*.json')))]
    old, new = grp(c, 'scenario'), grp([r for r in runs if r['controller'] == 'pid' and r['source'] == 'estimate'], 'scenario')
    out = ['| scenario | n | RMS x 3c → now [mm] | max x 3c → now [mm] | RMS y 3c → now [mm] | max y 3c → now [mm] | holds 3c → now | estops 3c → now | rejected scans now: ICP-invalid (not converged) / chi2 gate / stale |',
           '|---|---|---|---|---|---|---|---|---|']
    for s in ORDER:
        a, b = old.get((s,), []), new.get((s,), [])
        if not b:
            continue
        out.append(f'| {s} | {len(b)} | {ms(a, "rms_x_mm")} → {ms(b, "rms_x_mm")} | {ms(a, "max_x_mm", "{:.0f}")} → {ms(b, "max_x_mm", "{:.0f}")} | '
                   f'{ms(a, "rms_y_mm")} → {ms(b, "rms_y_mm")} | {ms(a, "max_y_mm")} → {ms(b, "max_y_mm")} | '
                   f'{tot(a, "hold_events")} → {tot(b, "hold_events")} | {tot(a, "estop_events")} → {tot(b, "estop_events")} | '
                   f'{tot(b, "rej_icp_invalid")} ({tot(b, "rej_not_converged")}) / {tot(b, "rej_gate_chi2")} / {tot(b, "rej_stale_scan")} of {tot(b, "lidar_msgs")} |')
    open(os.path.join(here, 'step1_vs_3c.md'), 'w').write('\n'.join(out) + '\n')
    print('\n'.join(out))
    sys.exit()

keys = sorted({k for r in runs for k in r if k != 'reject_log'})
with open(os.path.join(here, f'runs{sfx}.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows([{k: r.get(k) for k in keys} for r in runs])
g = grp(runs, 'scenario', 'controller', 'source')
out = ['| scenario | ctrl | input | n | RMS x [mm] | max x [mm] | RMS y [mm] | max y [mm] | RMS yaw [deg] | settle [s] | peak after event [mm] | effort dv RMS | sat [%] | holds | estops | left belt |',
       '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for s in ORDER:
    for c in ('ff_only', 'pid'):
        for src in ('estimate', 'oracle'):
            rs = g.get((s, c, src), [])
            if not rs:
                continue
            sat = vals(rs, 'sat_frac')
            out.append(f'| {s} | {c} | {src} | {len(rs)} | {ms(rs, "rms_x_mm")} | {ms(rs, "max_x_mm", "{:.0f}")} | {ms(rs, "rms_y_mm", "{:.2f}")} | '
                       f'{ms(rs, "max_y_mm", "{:.2f}")} | {ms(rs, "rms_yaw_deg", "{:.3f}")} | {ms(rs, "settle_s")} | {ms(rs, "peak_after_event_mm", "{:.0f}")} | '
                       f'{ms(rs, "effort_dv_rms", "{:.3f}")} | {100 * sat.mean() if len(sat) else 0:.1f} | {tot(rs, "hold_events")} | {tot(rs, "estop_events")} | {tot(rs, "left_belt")} |')
open(os.path.join(here, f'baseline_table{sfx}.md'), 'w').write('\n'.join(out) + '\n')
cost = ['| scenario | ctrl | RMS x est / oracle / cost [mm] | max x est / oracle / cost [mm] | RMS y est / oracle / cost [mm] | max y est / oracle / cost [mm] | estimator RMS error x / y [mm] |',
        '|---|---|---|---|---|---|---|']


def m(rs, k):
    a = vals(rs, k)
    return a.mean() if len(a) else float('nan')


for s in ORDER:
    for c in ('ff_only', 'pid'):
        e, o = g.get((s, c, 'estimate'), []), g.get((s, c, 'oracle'), [])
        if not e or not o:
            continue
        cells = []
        for k, f in (('rms_x_mm', '{:.1f}'), ('max_x_mm', '{:.0f}'), ('rms_y_mm', '{:.2f}'), ('max_y_mm', '{:.2f}')):
            a, b = m(e, k), m(o, k)
            cells.append((f + ' / ' + f + ' / ' + ('+' if a - b >= 0 else '') + f).format(a, b, a - b))
        cost.append(f'| {s} | {c} | ' + ' | '.join(cells) + f' | {m(e, "est_rms_x_mm"):.1f} / {m(e, "est_rms_y_mm"):.1f} |')
open(os.path.join(here, f'estimation_cost{sfx}.md'), 'w').write('\n'.join(cost) + '\n')
print('\n'.join(out)); print(); print('\n'.join(cost))

# plot: RMS x and max x per scenario, four bars (ctrl x input)
fig, ax = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
w, xs = 0.2, np.arange(len(ORDER))
for ai, (k, lab) in enumerate((('rms_x_mm', 'RMS x [mm]'), ('max_x_mm', 'max |x| [mm]'))):
    for i, (c, src) in enumerate((('ff_only', 'estimate'), ('ff_only', 'oracle'), ('pid', 'estimate'), ('pid', 'oracle'))):
        mu = [m(g.get((s, c, src), []), k) for s in ORDER]
        sd = [vals(g.get((s, c, src), []), k).std() if len(vals(g.get((s, c, src), []), k)) else 0 for s in ORDER]
        ax[ai].bar(xs + (i - 1.5) * w, mu, w, yerr=sd, label=f'{c} / {src}', capsize=2)
    ax[ai].set_ylabel(lab); ax[ai].set_yscale('symlog', linthresh=10)
ax[0].legend(ncol=4)
ax[1].set_xticks(xs); ax[1].set_xticklabels(ORDER, rotation=35, ha='right')
fig.suptitle(f'PID baseline {sfx[1:] if sfx else "v1"}: FF_ONLY and PID, estimate vs oracle (mean ± std of 3 repeats)')
fig.tight_layout(); fig.savefig(os.path.join(here, f'baseline_plots{sfx}.pdf'))
