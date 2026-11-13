"""Shared figure style and data access for the paper figures (Elsevier single column 90 mm, double column 190 mm)."""
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS = os.path.dirname(ROOT)
DATA = os.path.join(ROOT, 'data')
FIG = os.path.join(ROOT, 'figures')
MM = 1 / 25.4
COL = {'pid': '#1f77b4', 'smc': '#2ca02c', 'adrc': '#d62728', 'pidslow': '#9467bd', 'pidbase': '#7f7f7f'}
NAME = {'pid': 'PID', 'smc': 'SMC', 'adrc': 'ADRC', 'pidslow': 'PID, slow lateral', 'pidbase': 'PID (baseline)'}
plt.rcParams.update({'font.size': 8, 'axes.titlesize': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
                     'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 300, 'font.family': 'serif'})


def rd(name):
    return list(csv.DictReader(open(os.path.join(DATA, name))))


def fl(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return np.nan


def save(fig, name):
    os.makedirs(FIG, exist_ok=True)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(FIG, f'{name}.{ext}'), bbox_inches='tight')
    print('wrote', os.path.join(FIG, name + '.pdf'))


def placeholder(ax, text):
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(True); s.set_linestyle('--'); s.set_color('0.5')
    ax.text(0.5, 0.5, text, ha='center', va='center', fontsize=7, color='0.35', transform=ax.transAxes, wrap=True)


def analysis_path():
    for p in ('analysis/disturbance', 'analysis/robot_bringup', 'analysis/lateral', 'docs/ground_truth'):
        sys.path.insert(0, os.path.join(WS, p))
