#!/usr/bin/env python3
"""Stage 3b: estimate-input rows after the lidar-delivery fix + controller hardening, side by side with Stage 3.

usage: python3 analysis/stage3b_report.py
Reads analysis/stage3/runs.csv (old) and analysis/stage3b/csv/*.json (new); writes analysis/stage3b/{runs.csv,
comparison_table.md, estop_causes.md, stage3b_plots.pdf}.
"""
import csv
import glob
import json
import os
from collections import defaultdict

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

here = os.path.dirname(os.path.abspath(__file__))
old_rows = [r for r in csv.DictReader(open(os.path.join(here, 'stage3', 'runs.csv'))) if r['source'] == 'estimate']
new = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(here, 'stage3b', 'csv', '*.json')))]
oracle = [r for r in csv.DictReader(open(os.path.join(here, 'stage3', 'runs.csv'))) if r['source'] == 'oracle']
keys = sorted({k for r in new for k in r})
with open(os.path.join(here, 'stage3b', 'runs.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(new)


def group(rows):
    g = defaultdict(list)
    for r in rows:
        g[(r['scenario'], r['controller'])].append(r)
    return g


go, gn, gor = group(old_rows), group(new), group(oracle)
order = []
for r in new:
    if r['scenario'] not in order:
        order.append(r['scenario'])
order.sort(key=lambda s: ([x['kind'] for x in new if x['scenario'] == s][0] != 'steady', s))


def val(rs, k):
    v = np.array([float(r[k]) for r in rs if k in r and r[k] not in ('', 'nan') and float(r[k]) == float(r[k])])
    return v


def ms(rs, k, fmt='{:.1f}'):
    v = val(rs, k)
    if len(v) == 0:
        return '-'
    return (fmt + ' ± ' + fmt).format(v.mean(), v.std(ddof=1) if len(v) > 1 else 0.0)


cols = [('rms_x_mm', 'RMS x', '{:.1f}'), ('max_x_mm', 'max x', '{:.0f}'), ('rms_y_mm', 'RMS y', '{:.1f}'), ('max_y_mm', 'max y', '{:.1f}')]
L = ['| scenario | ctrl | metric | Stage 3 (old) | Stage 3b (new) | oracle (ref) |', '|---|---|---|---|---|---|']
for s in order:
    for c in ('ff_only', 'pid'):
        for k, lab, f in cols:
            L.append(f'| {s} | {c} | {lab} [mm] | {ms(go.get((s, c), []), k, f)} | {ms(gn.get((s, c), []), k, f)} | {ms(gor.get((s, c), []), k, f)} |')
        L.append(f'| {s} | {c} | estops / left belt | {sum(int(r["estop_events"]) for r in go.get((s, c), []))} / '
                 f'{sum(r["left_belt"] == "True" for r in go.get((s, c), []))} | '
                 f'{sum(int(r.get("estop_events", 0)) for r in gn.get((s, c), []))} / '
                 f'{sum(bool(r.get("left_belt")) for r in gn.get((s, c), []))} | - |')
open(os.path.join(here, 'stage3b', 'comparison_table.md'), 'w').write('\n'.join(L) + '\n')

# compact: RMS x/y and max x only
C = ['| scenario | ctrl | RMS x old → new [mm] | max x old → new [mm] | RMS y old → new [mm] | estops old → new | oracle RMS x |', '|---|---|---|---|---|---|---|']
for s in order:
    for c in ('ff_only', 'pid'):
        a, b = go.get((s, c), []), gn.get((s, c), [])
        C.append(f'| {s} | {c} | {ms(a, "rms_x_mm")} → {ms(b, "rms_x_mm")} | {ms(a, "max_x_mm", "{:.0f}")} → {ms(b, "max_x_mm", "{:.0f}")} | '
                 f'{ms(a, "rms_y_mm")} → {ms(b, "rms_y_mm")} | {sum(int(r["estop_events"]) for r in a)} → '
                 f'{sum(int(r.get("estop_events", 0)) for r in b)} | {ms(gor.get((s, c), []), "rms_x_mm")} |')
open(os.path.join(here, 'stage3b', 'comparison_compact.md'), 'w').write('\n'.join(C) + '\n')

causes = ('lidar_outage', 'watchdog', 'lateral_limit', 'longitudinal_limit')
E_ = ['| ctrl | runs | holds | ' + ' | '.join(f'hold {c}' for c in causes) + ' | estops | ' + ' | '.join(f'estop {c}' for c in causes) + ' |',
      '|---|---|---|' + '---|' * (2 * len(causes) + 1)]
for c in ('ff_only', 'pid'):
    rs = [r for r in new if r['controller'] == c]
    E_.append(f'| {c} | {len(rs)} | {sum(r.get("hold_events", 0) for r in rs)} | ' +
              ' | '.join(str(sum(r.get(f"hold_{k}", 0) for r in rs)) for k in causes) +
              f' | {sum(r.get("estop_events", 0) for r in rs)} | ' +
              ' | '.join(str(sum(r.get(f"estop_{k}", 0) for r in rs)) for k in causes) + ' |')
open(os.path.join(here, 'stage3b', 'estop_causes.md'), 'w').write('\n'.join(E_) + '\n')
print('\n'.join(C))
print()
print('\n'.join(E_))


def series(d, tag, suffix=''):
    p = os.path.join(here, d, 'csv', tag + suffix + '.csv')
    if not os.path.exists(p):
        return None
    rows = list(csv.DictReader(open(p)))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


with PdfPages(os.path.join(here, 'stage3b', 'stage3b_plots.pdf')) as pdf:
    for s in ('step_0.3_to_0.8', 'step_0.8_to_0.3', 'stop_0.8_to_0'):
        fig, ax = plt.subplots(4, 1, figsize=(8.5, 11), sharex=True)
        for d, ls in (('stage3', ':'), ('stage3b', '-')):
            g = series(d, f'{s}_pid_estimate_r1')
            dbg = series(d, f'{s}_pid_estimate_r1', '_dbg')
            if g is not None:
                ax[0].plot(g['t'], g['x'] * 1e3, ls, label=f'ground-truth x ({d})')
            if dbg is not None:
                ax[1].plot(dbg['t'], dbg['v_b_hat'], ls, label=f'v_b_hat ({d})')
                ax[2].plot(dbg['t'], dbg['i_x'], ls, label=f'I_x ({d})')
                ax[3].plot(dbg['t'], dbg['ex'] * 1e3, ls, label=f'estimated x ({d})')
        v0, v1 = (0.3, 0.8) if s.startswith('step_0.3') else (0.8, 0.3 if 'step' in s else 0.0)
        ax[1].step([0, 1, 8, 24], [0, v0, v1, v1], 'k--', lw=0.7, where='post', label='belt command')
        for a, lab in zip(ax, ('GT x [mm]', 'v_b_hat [m/s]', 'integrator I_x [m/s]', 'estimated x [mm]')):
            a.set_ylabel(lab)
            a.grid(alpha=0.3)
            a.legend(fontsize=7)
        ax[-1].set_xlabel('time [s]')
        fig.suptitle(f'{s}: PID on our estimate, repeat 1')
        fig.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)
