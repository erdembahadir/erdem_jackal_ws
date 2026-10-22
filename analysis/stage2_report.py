#!/usr/bin/env python3
"""Plots (PDF) and a markdown metrics table from the CSVs written by `ros2 run erdem_treadmill_sim eval_stage2`.

usage: python3 analysis/stage2_report.py [analysis/stage2]
Writes <dir>/stage2_plots.pdf and <dir>/metrics_table.md
"""
import csv
import glob
import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), 'stage2')


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}


summary = list(csv.DictReader(open(os.path.join(out, 'summary.csv'))))
order = [r['scenario'] for r in summary]

with PdfPages(os.path.join(out, 'stage2_plots.pdf')) as pdf:
    for name in order:
        p = os.path.join(out, 'csv', f'{name}_estimate.csv')
        if not os.path.exists(p):
            continue
        d, li = load(p), load(os.path.join(out, 'csv', f'{name}_icp.csv'))
        if not d:
            continue
        fig, ax = plt.subplots(5, 1, figsize=(8.5, 11), sharex=True)
        t = d['t']
        for a, key, pk, unit, sc in ((ax[0], 'ex', 'Pxx', 'mm', 1e3), (ax[1], 'ey', 'Pyy', 'mm', 1e3),
                                     (ax[2], 'eyaw', 'Pyawyaw', 'deg', 180 / np.pi)):
            sig = np.sqrt(d[pk]) * sc
            a.plot(t, d[key] * sc, lw=0.8, label='error (estimate - ground truth)')
            a.fill_between(t, -2 * sig, 2 * sig, alpha=0.2, color='tab:orange', label='reported +-2 sigma')
            a.set_ylabel(f'{key[1:]} error [{unit}]')
            a.grid(alpha=0.3)
        ax[0].legend(loc='upper right', fontsize=7)
        ax[3].plot(t, d['vb'], label='v_b estimate')
        ax[3].plot(t, d['vb_true'], '--', label='belt speed (commanded)')
        ax[3].set_ylabel('belt speed [m/s]')
        ax[3].legend(fontsize=7)
        ax[3].grid(alpha=0.3)
        ax[4].plot(t, d['nees'], lw=0.6, label='NEES (3 dof)')
        ax[4].axhline(3, color='k', lw=0.6)
        ax[4].axhline(7.81, color='r', lw=0.6, ls='--', label='95 % bound')
        ax[4].set_ylim(0, min(30, max(10, np.percentile(d['nees'], 99.5))))
        ax[4].set_ylabel('NEES')
        ax[4].set_xlabel('time [s]')
        ax[4].legend(fontsize=7)
        ax[4].grid(alpha=0.3)
        fig.suptitle(name)
        fig.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)
        if li:
            fig, ax = plt.subplots(3, 1, figsize=(8.5, 8), sharex=True)
            ax[0].plot(li['t'], li['ex'] * 1e3, label='x')
            ax[0].plot(li['t'], li['ey'] * 1e3, label='y')
            ax[0].set_ylabel('raw ICP error [mm]')
            ax[0].legend(fontsize=7)
            ax[1].semilogy(li['t'], li['eig0'], label='lambda_min')
            ax[1].semilogy(li['t'], li['eig1'], label='lambda_mid')
            ax[1].semilogy(li['t'], li['eig2'], label='lambda_max')
            ax[1].set_ylabel('Hessian eigenvalues / inlier')
            ax[1].legend(fontsize=7)
            ax[2].plot(li['t'], li['proc_ms'], label='ICP [ms]')
            ax[2].plot(li['t'], li['fitness'] * 1e3, label='fitness [mm]')
            ax[2].plot(li['t'], li['inlier_ratio'] * 10, label='inlier ratio x10')
            ax[2].set_xlabel('time [s]')
            ax[2].legend(fontsize=7)
            for a in ax:
                a.grid(alpha=0.3)
            fig.suptitle(f'{name}: registration')
            fig.tight_layout()
            pdf.savefig(fig)
            plt.close(fig)
    ok = [r for r in summary if 'rmse_x' in r and r['rmse_x'] not in ('', None)]
    if ok:
        fig, ax = plt.subplots(2, 2, figsize=(11, 8))
        x = np.arange(len(ok))
        lab = [r['scenario'] for r in ok]
        for a, keys, title, sc in ((ax[0, 0], ('rmse_x', 'rmse_y'), 'RMSE x, y [mm]', 1e3),
                                   (ax[0, 1], ('rmse_yaw_deg',), 'RMSE yaw [deg]', 1),
                                   (ax[1, 0], ('rmse_vb',), 'RMSE belt speed [m/s]', 1),
                                   (ax[1, 1], ('nees_mean',), 'mean NEES (ideal 3)', 1)):
            w = 0.8 / len(keys)
            for i, k in enumerate(keys):
                a.bar(x + i * w, [float(r[k]) * sc for r in ok], w, label=k)
            a.set_xticks(x + 0.4 - w / 2)
            a.set_xticklabels(lab, rotation=60, ha='right', fontsize=7)
            a.set_title(title)
            a.legend(fontsize=7)
        ax[1, 1].axhline(3, color='k', lw=0.6)
        fig.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)

cols = [('scenario', '{}'), ('rmse_x', '{:.1f}', 1e3), ('max_x', '{:.1f}', 1e3), ('rmse_y', '{:.1f}', 1e3),
        ('max_y', '{:.1f}', 1e3), ('rmse_yaw_deg', '{:.3f}'), ('max_yaw_deg', '{:.3f}'),
        ('rmse_vb', '{:.3f}'), ('nees_mean', '{:.2f}'), ('nees_in95', '{:.2f}'), ('valid_frac', '{:.2f}'),
        ('icp_ms_mean', '{:.1f}'), ('icp_ms_max', '{:.1f}'), ('estimator_cpu_pct_of_core', '{:.0f}')]
head = ['scenario', 'RMSE x [mm]', 'max x [mm]', 'RMSE y [mm]', 'max y [mm]', 'RMSE yaw [deg]', 'max yaw [deg]',
        'RMSE v_b [m/s]', 'NEES mean', 'NEES<95%', 'valid', 'ICP mean [ms]', 'ICP max [ms]', 'CPU [% core]']
lines = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
for r in summary:
    cells = []
    for c in cols:
        v = r.get(c[0], '')
        if c[0] == 'scenario':
            cells.append(v)
        elif v in ('', None):
            cells.append('FAILED' if 'error' in r and c[0] == 'rmse_x' else '-')
        else:
            cells.append(c[1].format(float(v) * (c[2] if len(c) > 2 else 1)))
    lines.append('| ' + ' | '.join(cells) + ' |')
open(os.path.join(out, 'metrics_table.md'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))
