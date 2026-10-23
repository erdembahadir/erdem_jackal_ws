#!/usr/bin/env python3
"""Tables (mean +- std over repeats) and plots from the runs written by `ros2 run erdem_treadmill_sim eval_stage3`.

usage: python3 analysis/stage3_report.py [analysis/stage3]
Writes <dir>/metrics_table.md, <dir>/runs.csv, <dir>/stage3_plots.pdf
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
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), 'stage3')
runs = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(out, 'csv', '*.json')))]
if not runs:
    sys.exit('no runs found')
keys = sorted({k for r in runs for k in r})
with open(os.path.join(out, 'runs.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(runs)

groups = defaultdict(list)
for r in runs:
    groups[(r['scenario'], r['controller'], r['source'])].append(r)
order = []
for r in runs:
    if r['scenario'] not in order:
        order.append(r['scenario'])
order.sort(key=lambda s: ([x['kind'] for x in runs if x['scenario'] == s][0] != 'steady', s))


def ms(rs, k, fmt='{:.1f}'):
    v = np.array([r[k] for r in rs if k in r and r[k] == r[k]], dtype=float)
    if len(v) == 0:
        return '-'
    return (fmt + ' ± ' + fmt).format(v.mean(), v.std(ddof=1) if len(v) > 1 else 0.0)


cols = [('rms_x_mm', 'RMS x [mm]', '{:.1f}'), ('max_x_mm', 'max x [mm]', '{:.0f}'), ('rms_y_mm', 'RMS y [mm]', '{:.1f}'),
        ('max_y_mm', 'max y [mm]', '{:.1f}'), ('rms_yaw_deg', 'RMS yaw [deg]', '{:.2f}'), ('settle_s', 'settle <10 mm [s]', '{:.1f}'),
        ('effort_dv_rms', 'RMS dv/dt [m/s²]', '{:.3f}'), ('effort_dw_rms', 'RMS dw/dt [rad/s²]', '{:.3f}'),
        ('sat_frac', 'sat. frac', '{:.2f}')]
lines = []
for source in ('estimate', 'oracle'):
    lines.append(f'\n### controller input: {source}\n')
    lines.append('| scenario | controller | n | ' + ' | '.join(c[1] for c in cols) + ' | estops | left belt |')
    lines.append('|' + '---|' * (len(cols) + 5))
    for s in order:
        for c in ('ff_only', 'pid'):
            rs = groups.get((s, c, source))
            if not rs:
                continue
            est = sum(r.get('estop_events', 0) for r in rs)
            left = sum(1 for r in rs if r.get('left_belt'))
            lines.append(f'| {s} | {c} | {len(rs)} | ' + ' | '.join(ms(rs, k, f) for k, _, f in cols) +
                         f' | {est} | {left}/{len(rs)} |')
open(os.path.join(out, 'metrics_table.md'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))


def series(tag):
    p = os.path.join(out, 'csv', tag + '.csv')
    if not os.path.exists(p):
        return None
    rows = list(csv.DictReader(open(p)))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


with PdfPages(os.path.join(out, 'stage3_plots.pdf')) as pdf:
    for s in order:
        fig, ax = plt.subplots(3, 1, figsize=(8.5, 10), sharex=True)
        for source, ls in (('estimate', '-'), ('oracle', ':')):
            for c, col in (('ff_only', 'tab:red'), ('pid', 'tab:blue')):
                d = series(f'{s}_{c}_{source}_r1')
                if d is None:
                    continue
                ax[0].plot(d['t'], d['x'] * 1e3, ls, color=col, lw=0.9, label=f'{c} / {source}')
                ax[1].plot(d['t'], d['y'] * 1e3, ls, color=col, lw=0.9)
                ax[2].plot(d['t'], np.degrees(d['yaw']), ls, color=col, lw=0.9)
        for a, lab in zip(ax, ('x [mm]', 'y [mm]', 'yaw [deg]')):
            a.set_ylabel(lab + ' (ground truth, rep 1)')
            a.axhline(0, color='k', lw=0.4)
            a.grid(alpha=0.3)
        ax[1].axhline(45, color='r', lw=0.5, ls='--')
        ax[1].axhline(-45, color='r', lw=0.5, ls='--')
        ax[0].legend(fontsize=7)
        ax[2].set_xlabel('time [s]')
        fig.suptitle(s)
        fig.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)
    fig, ax = plt.subplots(2, 2, figsize=(11, 8))
    x = np.arange(len(order))
    for a, k, title in ((ax[0, 0], 'rms_x_mm', 'RMS x [mm]'), (ax[0, 1], 'rms_y_mm', 'RMS y [mm]'),
                        (ax[1, 0], 'rms_yaw_deg', 'RMS yaw [deg]'), (ax[1, 1], 'effort_dv_rms', 'RMS dv/dt')):
        for i, (c, source, col, hatch) in enumerate((('ff_only', 'estimate', 'tab:red', ''), ('pid', 'estimate', 'tab:blue', ''),
                                                      ('pid', 'oracle', 'tab:cyan', '//'))):
            vals = []
            for s in order:
                rs = groups.get((s, c, source), [])
                v = [r[k] for r in rs if k in r and r[k] == r[k]]
                vals.append(np.mean(v) if v else np.nan)
            a.bar(x + i * 0.27, vals, 0.27, color=col, hatch=hatch, label=f'{c} / {source}')
        a.set_xticks(x + 0.27)
        a.set_xticklabels(order, rotation=70, ha='right', fontsize=6)
        a.set_title(title)
        a.set_yscale('log' if k != 'rms_yaw_deg' else 'linear')
        a.legend(fontsize=6)
    fig.tight_layout()
    pdf.savefig(fig)
    plt.close(fig)
