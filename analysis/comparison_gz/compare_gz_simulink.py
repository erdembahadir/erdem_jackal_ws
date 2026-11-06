#!/usr/bin/env python3
"""Gazebo against Simulink on the comparison protocol, PID and SMC, 1.0 km/h: one metrics table (protocol_metrics, the same
code for both: parity with the MATLAB metrics checked on the Simulink export) and a transients figure.

  python3 analysis/comparison_gz/compare_gz_simulink.py
        [--gz02 ~/erdem_jackal_data/protocol_gz_ramp02] [--gz05 ~/erdem_jackal_data/protocol_gz]
        [--sim ~/treadmill_matlab/simulink/results/comparison_20261106_noreset/mat] [--out analysis/comparison_gz/results]

One table per controller, columns: Simulink with the robot model (tag nominal); at the sim belt ramp 0.2 m/s^2 (since 6 Nov):
Simulink matched to the Gazebo sim (tag gzmatch02: that ramp + the sim's actuator fit) and Gazebo; the same at the old 0.5 m/s^2
(tag gzmatch; Gazebo runs of 6 Nov).  Mean [min, max] over the repeats / seeds.
"""
import argparse
import glob
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

from erdem_treadmill_tools import protocol_metrics as pm   # noqa: E402

COL = {'pid': '#2a78d6', 'smc': '#eb6834'}
INK = '#3d3d3b'


def fmt(vals, key=''):
    if not vals:
        return '–'
    v = [x for x in vals if x is not None and not math.isnan(x)]
    n = len(vals) - len(v)
    if not v:
        return 'n/a' if key.startswith('compute_') else 'n/s'
    f = lambda x: f'{x:.3g}'           # noqa: E731
    s = f(v[0]) if len(vals) == 1 else f'{f(np.mean(v))} [{f(min(v))}, {f(max(v))}]'
    return s + (f' ({n} of {len(vals)} n/s)' if n else '')


SETS = [('sim', 'Simulink, robot model (ramp 0.2)'), ('sim02', 'Simulink, Gazebo-matched, ramp 0.2'),
        ('gz02', 'Gazebo, ramp 0.2'), ('sim05', 'Simulink, Gazebo-matched, ramp 0.5'), ('gz05', 'Gazebo, ramp 0.5')]


def gz_runs(d, c):
    out = []
    for f in sorted(glob.glob(os.path.join(d, f'*_gz_{c}_1.0kmh_r*', 'bag.protocol_metrics.json'))):
        out.append(json.load(open(f))['metrics'])
    return out


def load(gz02, gz05, sim):
    runs = {}
    for c in ('pid', 'smc'):
        sims = lambda tag: [pm.read_sim_csv(d)[1] for d in sorted(glob.glob(os.path.join(sim, f'{tag}_{c}_1.0kmh_s*/')))]  # noqa
        runs[('sim', c)] = sims('nominal')
        runs[('sim02', c)] = sims('gzmatch02')
        runs[('sim05', c)] = sims('gzmatch')
        runs[('gz02', c)] = gz_runs(gz02, c)
        runs[('gz05', c)] = gz_runs(gz05, c)
    return runs


def table(runs, c):
    hdr = '| Metric | ' + ' | '.join(f'{name} (n={len(runs[(k, c)])})' for k, name in SETS) + ' |'
    md = [hdr, '|---|' + '---:|' * len(SETS)]
    for key, label in pm.TABLE:
        md.append(f'| {label} | ' + ' | '.join(fmt([r.get(key, math.nan) for r in runs[(k, c)]], key) for k, _ in SETS) + ' |')
    return '\n'.join(md)


def series(D, ax):
    t = D['pose_t']
    sp = pm.interp_previous(t, D['sp_t'], D['sp'])
    return t, 1e3 * (D['pose'][:, ax] - D['sp'][0, ax]), 1e3 * (sp[:, ax] - D['sp'][0, ax])


def figure(gz, sim, out, ramp):
    fig, axs = plt.subplots(2, 3, figsize=(13, 6.5), constrained_layout=True)
    for i, c in enumerate(('pid', 'smc')):
        srcs = []
        b = sorted(glob.glob(os.path.join(gz, f'*_gz_{c}_1.0kmh_r1', 'bag')))
        if b:
            srcs.append(('Gazebo r1', pm.read_bag(b[0], 0.5)[0], '-'))
        for tag, lab, ls in (('gzmatch02', 'Simulink, Gazebo-matched', '--'), ('nominal', 'Simulink, robot model', ':')):
            d = glob.glob(os.path.join(sim, f'{tag}_{c}_1.0kmh_s1/'))
            if d:
                srcs.append((lab, pm.read_sim_csv(d[0])[0], ls))
        for lab, D, ls in srcs:
            m = pm.metrics(D)
            for j, (ax, ref) in enumerate(((0, m['t0']), (0, D['sp_t'][1]), (1, D['sp_t'][3]))):
                t, y, s = series(D, ax)
                a = axs[i, j]
                a.plot(t - ref, y, ls, color=COL[c], lw=1.3 if ls == '-' else 1.1, label=lab)
                if lab.startswith('Gazebo') and j > 0:
                    a.step(t - ref, s, ':', color=INK, lw=0.9, where='post', label='setpoint')
        for j, (title, xl) in enumerate((('belt start', (-1, 15)), ('x step +50 mm', (-1, 19.9)), ('y step +10 mm', (-1, 19.9)))):
            a = axs[i, j]
            a.set_xlim(*xl)
            a.grid(alpha=0.25)
            a.set_title(f'{c.upper()}: {title}', fontsize=10, color=INK)
            a.set_xlabel('t - event [s]', fontsize=9)
            a.set_ylabel(('x' if j < 2 else 'y') + ' - nominal setpoint [mm]', fontsize=9)
            a.tick_params(labelsize=8)
        axs[i, 0].legend(fontsize=8, frameon=False, loc='lower right')
    fig.suptitle(f'Comparison protocol, 1.0 km/h, belt ramp {ramp} m/s$^2$: Gazebo against Simulink (localizer pose)', fontsize=11, color=INK)
    fig.savefig(os.path.join(out, 'gz_vs_simulink_transients.png'), dpi=120)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gz02', default=os.path.expanduser('~/erdem_jackal_data/protocol_gz_ramp02'))
    ap.add_argument('--gz05', default=os.path.expanduser('~/erdem_jackal_data/protocol_gz'))
    ap.add_argument('--sim', default=os.path.expanduser('~/treadmill_matlab/simulink/results/comparison_20261106_noreset/mat'))
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = load(a.gz02, a.gz05, a.sim)
    with open(os.path.join(a.out, 'gz_vs_simulink.md'), 'w') as f:
        f.write('# Comparison protocol, 1.0 km/h: Simulink and Gazebo (generated by compare_gz_simulink.py)\n\n')
        f.write('Localizer pose, mean [min, max] over seeds / repeats; n/s = not settled in the 20 s window; n/a = not measured '
                '(computation time: only the robot / Gazebo node measures it, since 6 Nov). Gazebo-matched Simulink = the '
                "sim's belt ramp and actuator fit. Belt ramp 0.2 m/s^2 = treadmill.yaml since 6 Nov (measured console "
                'start / STOP); 0.5 = the sim before.\n\n')
        for c in ('pid', 'smc'):
            f.write(f'## {c.upper()}\n\n' + table(runs, c) + '\n\n')
    figure(a.gz02, a.sim, a.out, 0.2)


if __name__ == '__main__':
    main()
