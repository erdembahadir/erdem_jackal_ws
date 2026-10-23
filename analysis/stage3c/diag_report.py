#!/usr/bin/env python3
"""Stage 3c part 1: what causes a hold?  usage: python3 analysis/stage3c/diag_report.py [DIAG_DIR]

For every run in DIAG_DIR/csv: one figure page (scan arrival, estimate validity / lidar age / ICP fitness, supervisor and
controller flags, integrator and P term, x error) and one line per hold with the condition that set it:
  estimate.valid = init && lidar_age < 0.3 s && last_lidar_valid           (treadmill_ekf_node)
  lidar msg valid = converged && inlier_ratio >= 0.3 && fitness <= 0.06 && inliers >= 80   (lidar_localizer_node)
  lidar_age grows when scans are missing, ICP-invalid, or valid but rejected by the EKF chi2 gate (25).
"""
import csv
import glob
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

here = os.path.dirname(os.path.abspath(__file__))
d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, 'diag')
MAX_FIT, MIN_INL, MIN_RATIO, TIMEOUT = 0.06, 80, 0.3, 0.3
lines = []


def classify(t_hold, L, Est):
    """Condition behind the estimate going invalid just before t_hold."""
    e = Est[(Est[:, 0] <= t_hold + 0.02)]
    if not len(e):
        return 'no estimate'
    last_valid_t = e[e[:, 6] > 0.5][-1, 0] if (e[:, 6] > 0.5).any() else e[0, 0]
    win = (L[:, 0] > last_valid_t - 0.15) & (L[:, 0] <= t_hold + 0.02)
    w = L[win]
    if not len(w):
        return 'scan_gap (no lidar pose message in the 0.3 s before)'
    bad = w[w[:, 2] < 0.5]
    parts = []
    if len(bad):
        why = []
        if (bad[:, 6] < 0.5).any():
            why.append('not converged')
        if (bad[:, 3] > MAX_FIT).any():
            why.append(f'fitness {bad[:, 3].max():.3f} > {MAX_FIT}')
        if (bad[:, 4] < MIN_RATIO).any():
            why.append(f'inlier_ratio {bad[:, 4].min():.2f} < {MIN_RATIO}')
        if (bad[:, 5] < MIN_INL).any():
            why.append(f'inliers {int(bad[:, 5].min())} < {MIN_INL}')
        parts.append(f'icp_invalid x{len(bad)}/{len(w)} scans (' + ', '.join(why or ['?']) + ')')
    good = w[w[:, 2] > 0.5]
    if len(good) and (len(bad) < len(w)):
        # valid scans that did not refresh the estimate -> EKF chi2 gate (or scan older than the history)
        parts.append(f'{len(good)} valid scans but lidar_age still > {TIMEOUT}: EKF chi2 gate rejects' if not len(bad)
                     else f'{len(good)} valid scans between')
    return '; '.join(parts) or 'unknown'


pdf = PdfPages(os.path.join(d, 'diag_plots.pdf'))
for f in sorted(glob.glob(os.path.join(d, 'csv', '*_x.npz'))):
    tag = os.path.basename(f)[:-6]
    z = np.load(f, allow_pickle=True)
    L, Est, Sup, Dbg, Ev = z['lidar'], z['est'], z['sup'], z['dbg'], z['events']
    gt = np.genfromtxt(os.path.join(d, 'csv', tag + '.csv'), delimiter=',', names=True)
    meta = json.load(open(os.path.join(d, 'csv', tag + '.json')))
    holds = [(float(t), k) for t, k in Ev if k.startswith('hold')]
    res = [(float(t), k) for t, k in Ev if k.startswith('resume')]
    lines.append(f'## {tag}: {len(holds)} holds, {meta.get("jump_events", 0)} jump detections, reentry active '
                 f'{100 * meta.get("reentry_frac", 0):.0f} % of the run, RMS x {meta.get("rms_x_mm", float("nan")):.1f} mm, '
                 f'est valid {100 * meta.get("valid_frac_est", 0):.1f} %')
    for t, k in holds:
        r = [tt for tt, _ in res if tt > t]
        dur = (r[0] - t) if r else float('nan')
        i = np.searchsorted(Est[:, 0], t)
        age = Est[min(i, len(Est) - 1), 7]
        lines.append(f'- hold at t={t:.2f} s ({k}), lasted {dur:.2f} s, lidar_age at hold {age:.2f} s: {classify(t, L, Est)}')
    # lidar message statistics
    inval = int((L[:, 2] < 0.5).sum())
    gaps = np.diff(L[:, 1])
    lines.append(f'- lidar poses: {len(L)} msgs, {inval} ICP-invalid, scan-stamp gaps > 0.15 s: {int((gaps > 0.15).sum())}, '
                 f'estimate msgs: {len(Est)}, invalid: {int((Est[:, 6] < 0.5).sum())}')
    lines.append('')

    fig, ax = plt.subplots(6, 1, figsize=(11, 13), sharex=True)
    ax[0].vlines(L[:, 1], 0, 1, color='tab:blue', lw=0.4, label='scan stamp')
    ax[0].vlines(L[L[:, 2] < 0.5, 1], 0, 1, color='tab:red', lw=1.2, label='ICP invalid')
    ax[0].set_yticks([]); ax[0].legend(loc='upper right', ncol=2); ax[0].set_ylabel('scan arrival')
    ax[1].plot(Est[:, 0], Est[:, 7], label='lidar_age [s]')
    ax[1].axhline(TIMEOUT, color='k', ls=':', lw=0.8)
    ax[1].plot(Est[:, 0], Est[:, 6] * 0.1, label='estimate.valid (x0.1)', color='tab:green')
    ax[1].plot(L[:, 1], L[:, 3], '.', ms=2, label='ICP fitness [m]', color='tab:orange')
    ax[1].axhline(MAX_FIT, color='tab:orange', ls=':', lw=0.8)
    ax[1].set_ylim(0, 0.5); ax[1].legend(loc='upper right', ncol=3)
    ax[2].step(Sup[:, 0], Sup[:, 1], where='post', label='supervisor 0 normal / 1 hold / 2 estop')
    ax[2].step(Dbg[:, 0], Dbg[:, 8] * 0.5, where='post', label='freeze (x0.5)')
    ax[2].step(Dbg[:, 0], Dbg[:, 9] * 0.3, where='post', label='bumpless re-entry (x0.3)')
    ax[2].step(Dbg[:, 0], Dbg[:, 7] * -0.2, where='post', label='controller valid (x-0.2)')
    ax[2].legend(loc='upper right', ncol=2)
    ax[3].plot(Dbg[:, 0], Dbg[:, 4], label='integrator I_x [m/s]'); ax[3].plot(Dbg[:, 0], Dbg[:, 5], label='P term [m/s]')
    ax[3].legend(loc='upper right')
    ax[4].plot(gt['t'], gt['x'] * 1e3, label='x error, ground truth [mm]')
    ax[4].plot(Dbg[:, 0], Dbg[:, 1] * 1e3, label='x error, estimate [mm]', lw=0.8)
    ax[4].legend(loc='upper right')
    ax[5].plot(Dbg[:, 0], Dbg[:, 10], label='jump detections (cumulative)'); ax[5].legend(loc='upper left')
    ax[5].set_xlabel('t [s]')
    for a in ax:
        for t, _ in holds:
            a.axvline(t, color='r', alpha=0.25, lw=0.8)
    fig.suptitle(tag + '   (red lines = hold onsets)')
    fig.tight_layout()
    pdf.savefig(fig)
    plt.close(fig)
pdf.close()
open(os.path.join(d, 'hold_causes.md'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))
