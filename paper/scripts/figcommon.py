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
# Elsevier 5p two-column layout (elsarticle [5p,twocolumn]): \textwidth 522 pt = 183.5 mm, \columnwidth 252 pt = 88.6 mm; figures are drawn at these widths and placed at 100 %
DOUBLE, SINGLE = 183.0, 88.0
COL = {'pid': '#1f77b4', 'smc': '#2ca02c', 'adrc': '#d62728', 'pidslow': '#9467bd', 'pidbase': '#7f7f7f', 'pi': '#ff7f0e'}
MRK = {'pid': 'o', 'smc': 's', 'adrc': '^', 'pidslow': 'D', 'pidbase': 'v', 'pi': 'P'}
NAME = {'pid': 'PID', 'smc': 'SMC', 'adrc': 'ADRC', 'pidslow': 'PID-slow', 'pidbase': 'baseline PID', 'pi': 'PI'}
# final print size: single column 88 mm, double 183 mm; every font >= 7 pt at that size
plt.rcParams.update({'font.size': 8, 'axes.titlesize': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7, 'legend.title_fontsize': 7,
                     'axes.linewidth': 0.6, 'lines.linewidth': 1.0, 'xtick.major.width': 0.6, 'ytick.major.width': 0.6, 'pdf.fonttype': 42,
                     'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 300, 'font.family': 'serif'})


def rd(name):
    return list(csv.DictReader(open(os.path.join(DATA, name))))


def fl(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return np.nan


def save(fig, name):
    """Saved at the drawn size (no tight bbox cropping that would change the print size)."""
    os.makedirs(FIG, exist_ok=True)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(FIG, f'{name}.{ext}'))
    print('wrote', os.path.join(FIG, name + '.pdf'))


def placeholder(ax, text):
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(True); s.set_linestyle('--'); s.set_color('0.5')
    ax.text(0.5, 0.5, text, ha='center', va='center', fontsize=7, color='0.35', transform=ax.transAxes, wrap=True)


def analysis_path():
    for p in ('analysis/disturbance', 'analysis/robot_bringup', 'analysis/lateral', 'docs/ground_truth'):
        sys.path.insert(0, os.path.join(WS, p))
