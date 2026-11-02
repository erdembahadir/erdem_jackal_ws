#!/usr/bin/env python3
"""Builds docs/report/figures/ from the repositories (called by build.sh; safe to re-run).

  1. data figures computed here from repo files (baseline v1.2 matrix, voxel-bias sweep)
  2. copies of result plots from erdem_jackal_ws/analysis and ~/treadmill_matlab/simulink/results (compressed)
  3. Simulink model images (figures/raw_simulink/, exported from MATLAB by diagrams/export_simulink.m) compressed
  4. diagrams: Graphviz (*.dot) and matplotlib (*.py) sources in diagrams/ -> figures/diag_*.png (+ .pdf for the LaTeX build)

Every output PNG is passed through compress_png.py (< 480 KB). Figures added by hand with add_figure.sh (figures/<date>_*.png)
are not touched.
"""
import csv
import os
import re
import shutil
import subprocess
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPORT = os.path.dirname(HERE)
WS = os.path.abspath(os.path.join(REPORT, '..', '..'))
MATLAB = os.path.expanduser('~/treadmill_matlab')
FIG = os.path.join(REPORT, 'figures')
DIAG = os.path.join(REPORT, 'diagrams')
TMP = os.path.join(REPORT, 'build', 'tmp')
COMPRESS = os.path.join(HERE, 'compress_png.py')

COPIES = {   # figure name -> source (relative to the workspace or absolute)
    'lab_g2_overview': 'analysis/lab_20261028/g2_overview.png',
    'lab_g2_zoom_steady': 'analysis/lab_20261028/g2_zoom_steady0278.png',
    'lab_g2_belt_speed': 'analysis/lab_20261028/g2_belt_speed.png',
    'lab_g2_zoom_fault': 'analysis/lab_20261028/g2_zoom_fault.png',
    'lab_g2c_vs_g2': 'analysis/lab_20261028/g2c_vs_g2.png',
    'lab_g2r_overview': 'analysis/lab_20261028/g2r_overview.png',
    'lab_g2r_fault_track': 'analysis/lab_20261028/g2r_fault_track.png',
    'viz_preview': 'analysis/robot_bringup/results/viz_preview.png',
    'slx_g2c_model_vs_robot': f'{MATLAB}/simulink/results/g2c_model_vs_robot.png',
    'slx_g2c_belt_start': f'{MATLAB}/simulink/results/g2c_belt_start.png',
    'slx_g2r_saturation': f'{MATLAB}/simulink/results/g2r_saturation.png',
    'slx_g2r_push': f'{MATLAB}/simulink/results/g2r_push.png',
    'slx_oscillation': f'{MATLAB}/simulink/results/oscillation_g2.png',
    'slx_bode_longitudinal': f'{MATLAB}/simulink/results/bode_longitudinal.png',
    'slx_bode_feedforward': f'{MATLAB}/simulink/results/bode_feedforward_loop.png',
    'slx_bode_lateral': f'{MATLAB}/simulink/results/bode_lateral.png',
}
DOT = {'control_block': 'neato -n2', 'loop_longitudinal': 'dot', 'loop_lateral': 'dot', 'software_robot': 'neato -n2', 'software_pc': 'neato -n2',
       'deployment': 'dot', 'supervisor_states': 'dot', 'frames_tf': 'dot'}
PY = ['frames', 'timing']


def compress(src, name, max_kb=480):
    out = os.path.join(FIG, name + '.png')
    subprocess.run([sys.executable, COMPRESS, src, out, '--max-kb', str(max_kb)], check=True)


def fig_baseline():
    rows = list(csv.DictReader(open(os.path.join(WS, 'analysis/baseline_v1/runs_v1.2.csv'))))
    order = ['steady_belt0.3_inc0', 'steady_belt0.5_inc0', 'steady_belt0.8_inc0', 'steady_belt0.3_inc6', 'steady_belt0.5_inc6',
             'steady_belt0.8_inc6', 'step_0.3_to_0.8', 'step_0.8_to_0.3', 'stop_0.8_to_0', 'push_longitudinal_belt0.5',
             'push_lateral_belt0.5']
    short = ['0.3 flat', '0.5 flat', '0.8 flat', '0.3 6 %', '0.5 6 %', '0.8 6 %', 'step 0.3>0.8', 'step 0.8>0.3', 'stop 0.8>0',
             'push x', 'push y']
    d = defaultdict(list)
    for r in rows:
        d[(r['scenario'], r['controller'], r['source'])].append(float(r['rms_x_mm']))
    series = [('pid', 'oracle', 'PID, true state (oracle)', '#2a78d6'), ('pid', 'estimate', 'PID, onboard estimate', '#1baf7a'),
              ('ff_only', 'oracle', 'feed-forward only, oracle', '#eda100'), ('ff_only', 'estimate', 'feed-forward only, estimate', '#eb6834')]
    fig, ax = plt.subplots(figsize=(11, 4.2))
    w = 0.2
    x = np.arange(len(order))
    for i, (c, s, lab, col) in enumerate(series):
        m = [np.mean(d[(sc, c, s)]) for sc in order]
        e = [np.std(d[(sc, c, s)]) for sc in order]
        ax.bar(x + (i - 1.5) * w, m, w * 0.92, yerr=e, color=col, label=lab, capsize=2, error_kw=dict(lw=0.8))
    ax.set_yscale('log'); ax.set_ylim(0.08, 8000); ax.set_ylabel('RMS x error vs ground truth [mm]')
    ax.set_xticks(x); ax.set_xticklabels(short, fontsize=9)
    ax.grid(axis='y', alpha=0.2, which='both')
    ax.legend(fontsize=8.5, ncol=4, frameon=False, loc='upper left')
    ax.set_title('Simulation baseline v1.2: 11 scenarios x 3 repeats (mean, bar = std), before the voxel fix (source_voxel 0.08)', fontsize=10)
    fig.tight_layout()
    p = os.path.join(TMP, 'baseline.png'); fig.savefig(p, dpi=170); plt.close(fig)
    compress(p, 'data_baseline_v12')


def fig_voxel():
    txt = open(os.path.join(WS, 'analysis/estimator_eval/results/sweep.md')).read()
    sec = txt.split('### Bias curve along x')[1].split('## Timing')[0]
    lines = [l for l in sec.splitlines() if l.startswith('|') and not l.startswith('|---')]
    head = [h.strip() for h in lines[0].strip('|').split('|')]
    data = defaultdict(list)
    seen = set()
    for l in lines[1:]:
        cells = [c.strip() for c in l.strip('|').split('|')]
        dpos = float(cells[0])
        if dpos in seen:
            continue
        seen.add(dpos)
        for h, c in zip(head[1:], cells[1:]):
            if c not in ('-', ''):
                data[h].append((dpos, float(c)))
    fig, ax = plt.subplots(figsize=(9, 3.4))
    for name, col in (('plain0.08', '#eb6834'), ('plain0.04', '#eda100'), ('plain0.02', '#2a78d6')):
        pts = sorted(data[name])
        ax.plot([p[0] for p in pts], [p[1] for p in pts], marker='o', ms=3, lw=1.6, color=col,
                label=f'source voxel {name[5:]} m')
    ax.axhline(0, color='#888888', lw=0.8)
    ax.set_xlabel('robot position relative to the taught pose x0 [mm] (sim sweep, 5 mm steps)')
    ax.set_ylabel('ICP x - ground truth [mm]')
    ax.legend(frameon=False, fontsize=9)
    ax.grid(alpha=0.2)
    ax.set_title('Registration bias is periodic in the position with period = voxel leaf (estimator_eval sweep, offline replay)', fontsize=10)
    fig.tight_layout()
    p = os.path.join(TMP, 'voxel.png'); fig.savefig(p, dpi=170); plt.close(fig)
    compress(p, 'data_voxel_bias')


def diagrams():
    for name, tool in DOT.items():
        src = os.path.join(DIAG, name + '.dot')
        png = os.path.join(TMP, name + '.png')
        subprocess.run(tool.split() + ['-Tpng', '-Gdpi=200', src, '-o', png], check=True)
        subprocess.run(tool.split() + ['-Tpdf', src, '-o', os.path.join(FIG, 'diag_' + name + '.pdf')], check=True)
        compress(png, 'diag_' + name)
    for name in PY:
        png = os.path.join(TMP, name + '.png')
        subprocess.run([sys.executable, os.path.join(DIAG, name + '.py'), png, os.path.join(FIG, 'diag_' + name + '.pdf')], check=True)
        compress(png, 'diag_' + name)


def copies():
    for name, src in COPIES.items():
        path = src if os.path.isabs(src) else os.path.join(WS, src)
        if os.path.exists(path):
            compress(path, name)
        else:
            print(f'missing source for {name}: {path}', file=sys.stderr)
    raw = os.path.join(FIG, 'raw_simulink')
    if os.path.isdir(raw):
        for f in sorted(os.listdir(raw)):
            if f.endswith('.png'):
                compress(os.path.join(raw, f), f[:-4].replace('station_keeping', 'model'), max_kb=450)


def main():
    os.makedirs(TMP, exist_ok=True)
    fig_baseline()
    fig_voxel()
    copies()
    diagrams()
    shutil.rmtree(TMP, ignore_errors=True)


if __name__ == '__main__':
    main()
