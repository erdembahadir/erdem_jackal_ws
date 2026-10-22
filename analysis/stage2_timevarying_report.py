#!/usr/bin/env python3
"""Plots and tables for the time-varying belt-speed evaluation (eval_stage2 --tv, one run per sigma_vb_walk).

usage: python3 analysis/stage2_timevarying_report.py [analysis/stage2]
Writes <dir>/stage2_timevarying_plots.pdf and <dir>/timevarying_tables.md
"""
import csv
import glob
import os
import re
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), 'stage2')
files = sorted(glob.glob(os.path.join(out, 'summary_timevarying_vb*.csv')),
               key=lambda p: float(re.search(r'vb([0-9.]+)\.csv', p).group(1)))
sweeps = {}
for f in files:
    v = float(re.search(r'vb([0-9.]+)\.csv', f).group(1))
    sweeps[v] = {r['scenario']: r for r in csv.DictReader(open(f))}
scen = list(next(iter(sweeps.values())).keys())


def num(r, k, scale=1.0):
    try:
        return float(r[k]) * scale
    except (KeyError, ValueError, TypeError):
        return float('nan')


def load(name, v):
    p = os.path.join(out, 'csv', f'{name}_vb{v}_estimate.csv')
    if not os.path.exists(p):
        return None
    rows = list(csv.DictReader(open(p)))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


with PdfPages(os.path.join(out, 'stage2_timevarying_plots.pdf')) as pdf:
    for name in scen:
        fig, ax = plt.subplots(3, 1, figsize=(8.5, 10), sharex=True)
        truth_done = False
        for v in sweeps:
            d = load(name, v)
            if d is None:
                continue
            if not truth_done:
                ax[0].plot(d['t'], d['vb_true'], 'k--', lw=1.2, label='belt speed (ground truth)')
                truth_done = True
            ax[0].plot(d['t'], d['vb'], lw=0.9, label=f'v_b estimate, sigma_vb_walk={v}')
            ax[1].plot(d['t'], d['ex'] * 1e3, lw=0.7, label=f'sigma_vb_walk={v}')
            ax[2].plot(d['t'], d['valid'] * 0 + d['lidar_age'], lw=0.7, label=f'sigma_vb_walk={v}')
        ax[0].set_ylabel('belt speed [m/s]')
        ax[0].legend(fontsize=7)
        ax[1].set_ylabel('x error [mm]')
        ax[2].set_ylabel('lidar age [s]')
        ax[2].axhline(0.3, color='r', lw=0.6, ls='--')
        ax[2].set_xlabel('time [s]')
        ax[2].set_ylim(0, 2.5)
        for a in ax:
            a.grid(alpha=0.3)
        fig.suptitle(name)
        fig.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    vs = list(sweeps)
    steady = [np.nanmean([num(sweeps[v][s], 'vb_steady_rmse_before') for s in scen]) for v in vs]
    conv = [np.nanmean([num(sweeps[v][s], 'tconv_from_truth_done_s') for s in scen if 'ramp' not in s]) for v in vs]
    ax[0].plot(vs, np.array(steady) * 1e3, 'o-')
    ax[0].set_xscale('log')
    ax[0].set_xlabel('sigma_vb_walk [m/s/sqrt(s)]')
    ax[0].set_ylabel('steady-state v_b RMSE [mm/s]')
    ax[1].plot(vs, conv, 'o-', color='tab:red')
    ax[1].set_xscale('log')
    ax[1].set_xlabel('sigma_vb_walk [m/s/sqrt(s)]')
    ax[1].set_ylabel('mean time to |v_b error| < 0.05 m/s after the truth settles [s]')
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    pdf.savefig(fig)
    plt.close(fig)

cols = [('tconv_from_command_s', 'conv. from command [s]', '{:.2f}', 1), ('tconv_from_truth_done_s', 'conv. from truth settled [s]', '{:.2f}', 1),
        ('vb_peak_err', 'peak v_b err (valid) [m/s]', '{:.3f}', 1), ('peak_ex_mm', 'peak x err (valid) [mm]', '{:.0f}', 1),
        ('peak_ey_mm', 'peak y err [mm]', '{:.1f}', 1), ('peak_eyaw_deg', 'peak yaw err [deg]', '{:.2f}', 1),
        ('max_lidar_age_s', 'max lidar gap [s]', '{:.2f}', 1), ('peak_ex_mm_incl_outage', 'peak x incl. outages [mm]', '{:.0f}', 1),
        ('vb_steady_rmse_before', 'steady v_b RMSE [mm/s]', '{:.1f}', 1e3), ('rmse_x', 'RMSE x [mm]', '{:.1f}', 1e3),
        ('rmse_y', 'RMSE y [mm]', '{:.1f}', 1e3), ('rmse_yaw_deg', 'RMSE yaw [deg]', '{:.3f}', 1),
        ('nees_mean', 'NEES mean', '{:.2f}', 1)]
lines = []
for v in sweeps:
    lines.append(f'\n#### sigma_vb_walk = {v} m/s/sqrt(s)\n')
    lines.append('| scenario | ' + ' | '.join(c[1] for c in cols) + ' |')
    lines.append('|' + '---|' * (len(cols) + 1))
    for s in scen:
        r = sweeps[v][s]
        lines.append(f'| {s} | ' + ' | '.join(c[2].format(num(r, c[0], c[3])) for c in cols) + ' |')
open(os.path.join(out, 'timevarying_tables.md'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))
