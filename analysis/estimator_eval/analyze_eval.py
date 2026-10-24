#!/usr/bin/env python3
"""Analyse replay_eval.py output.

usage: python3 analyze_eval.py BAG_NAME [--eval-dir ~/erdem_jackal_data/estimator_eval] [--bag-dir ~/erdem_jackal_data/sim_bags] [--variants a b ...]
  sweep bags (markers `pose x y`): registration bias vs position (ICP minus ground truth, per pose mean and std), peak / RMS of the bias curve, noise, timing
  closed-loop bags (run_*): ICP and EKF error vs ground truth in the metric window (bias, std, RMS), timing
  real bags (no ground truth): timing only
-> analysis/estimator_eval/results/<bag>.md (+ <bag>_bias.pdf for sweeps)
Timing: latency_ms = scan received -> pose published (crop, voxel, covariances, registration), processing_ms = registration only (wall clock of the machine
that ran the replay).
"""
import argparse
import os

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('bag')
ap.add_argument('--eval-dir', default=os.path.expanduser('~/erdem_jackal_data/estimator_eval'))
ap.add_argument('--bag-dir', default=os.path.expanduser('~/erdem_jackal_data/sim_bags'))
ap.add_argument('--variants', nargs='*')
ap.add_argument('--settle', type=float, default=1.0, help='s after a pose marker before scans count (guess convergence after the teleport)')
ap.add_argument('--ns', default='j100_0000')
ap.add_argument('--machine', default='', help='label for the timing table (e.g. the robot)')
a = ap.parse_args()
d = os.path.join(os.path.expanduser(a.eval_dir), a.bag)
names = a.variants or sorted(f[:-4] for f in os.listdir(d) if f.endswith('.npz'))
data = {n: np.load(os.path.join(d, n + '.npz'), allow_pickle=True) for n in names}
out = [f'# {a.bag}' + (f' ({a.machine})' if a.machine else ''), '']


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float('nan')


def scan_stamps(bag, topic):
    """Header stamps of the scans in the bag (read from the raw CDR bytes: encapsulation 4 bytes, then sec, nanosec)."""
    import struct
    from rosbag2_py import SequentialReader, StorageFilter, StorageOptions, ConverterOptions
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id=''), ConverterOptions('', ''))
    r.set_filter(StorageFilter(topics=[topic]))
    out = []
    while r.has_next():
        _, raw, _ = r.read_next()
        sec, nsec = struct.unpack_from('<iI', raw, 4)
        out.append(sec + nsec * 1e-9)
    return np.array(out)


def expected_scans():
    """Scans after the reference capture (sim bags with markers); None for bags without markers."""
    ends = [t for t, m in markers0 if str(m) == 'capture_end']
    bag = os.path.join(os.path.expanduser(a.bag_dir), a.bag)
    if not ends or not os.path.exists(bag):
        return None
    st = scan_stamps(bag, f'/{a.ns}/sensors/lidar3d_0/points')
    return int((st > ends[0]).sum())


def timing_table():
    rows = ['| variant | scans processed / expected after the capture | source points | latency mean / p95 / max [ms] | registration mean / p95 / max [ms] | valid [%] |', '|---|---|---|---|---|---|']
    for n in names:
        L = data[n]['lidar']
        lat, proc = L[:, 11], L[:, 10]
        exp = EXPECTED if EXPECTED is not None else int(data[n]['nscans'])
        rows.append(f'| {n} | {len(L)} / {exp} | {L[:, 7].mean():.0f} | {lat.mean():.1f} / {pct(lat, 95):.1f} / {lat.max():.1f} | '
                    f'{proc.mean():.1f} / {pct(proc, 95):.1f} / {proc.max():.1f} | {100 * L[:, 4].mean():.1f} |')
    return rows


markers0 = data[names[0]]['markers']
EXPECTED = None
EXPECTED = expected_scans()
poses = [(t, *map(float, m.split()[1:3])) for t, m in markers0 if str(m).startswith('pose ')]
has_gt = not np.isnan(data[names[0]]['gt_at_lidar']).all()

if poses:                                                                     # ---------------- position sweep
    out += ['## Registration bias vs position (ICP minus ground truth, per pose mean over the scans after the settle time)', '']
    curves = {}
    for n in names:
        L, G = data[n]['lidar'], data[n]['gt_at_lidar']
        rows = []
        for i, (t, px, py) in enumerate(poses):
            t_end = poses[i + 1][0] if i + 1 < len(poses) else L[-1, 0] + 1
            sel = (L[:, 0] >= t + a.settle) & (L[:, 0] < t_end) & (L[:, 4] > 0.5)
            sel &= (np.abs(G[:, 0] - px) < 0.003) & (np.abs(G[:, 1] - py) < 0.003)
            if sel.sum() < 5:
                continue
            ex, ey = L[sel, 1] - G[sel, 0], L[sel, 2] - G[sel, 1]
            rows.append((G[sel, 0].mean(), G[sel, 1].mean(), ex.mean(), ex.std(), ey.mean(), ey.std(), sel.sum(), (L[sel, 3] - G[sel, 2]).mean()))
        curves[n] = np.array(rows)
    x0 = np.median([p[1] for p in poses])
    summ = ['| variant | x sweep: peak bias [mm] | x sweep: RMS of bias curve [mm] | x: mean within-pose std [mm] | x: total RMS error [mm] | y sweep: peak bias [mm] | y: RMS of bias curve [mm] | y: mean std [mm] | yaw bias RMS [mrad] |',
            '|---|---|---|---|---|---|---|---|---|']
    for n in names:
        c = curves[n]
        xs = c[np.abs(c[:, 1]) < 1e-3]
        ys = c[np.abs(c[:, 0] - x0) < 1e-3]
        mx = 1e3 * xs[:, 2]
        my = 1e3 * ys[:, 4]
        tot_x = np.sqrt((mx ** 2).mean() + (1e3 * xs[:, 3]).mean() ** 2)
        summ.append(f'| {n} | {np.abs(mx).max():.1f} | {np.sqrt((mx ** 2).mean()):.1f} | {1e3 * xs[:, 3].mean():.2f} | {tot_x:.1f} | {np.abs(my).max():.1f} | '
                    f'{np.sqrt((my ** 2).mean()):.1f} | {1e3 * ys[:, 5].mean():.2f} | {1e3 * np.sqrt((c[:, 7] ** 2).mean()):.2f} |')
    out += summ + ['', '### Bias curve along x (ICP x minus ground truth x, mm; position relative to x0)', '',
                   '| d [mm] | ' + ' | '.join(names) + ' |', '|---|' + '---|' * len(names)]
    base = curves[names[0]]
    xs0 = base[np.abs(base[:, 1]) < 1e-3]
    for r in xs0:
        cells = []
        for n in names:
            c = curves[n]
            m = c[(np.abs(c[:, 1]) < 1e-3) & (np.abs(c[:, 0] - r[0]) < 1e-3)]
            cells.append(f'{1e3 * m[0, 2]:+.1f}' if len(m) else '-')
        out.append(f'| {1e3 * (r[0] - x0):+.0f} | ' + ' | '.join(cells) + ' |')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 7))
        for n in names:
            c = curves[n]
            xs = c[np.abs(c[:, 1]) < 1e-3]
            ys = c[np.abs(c[:, 0] - x0) < 1e-3]
            ax[0].plot(1e3 * (xs[:, 0] - x0), 1e3 * xs[:, 2], 'o-', ms=3, label=n)
            ax[1].plot(1e3 * ys[:, 1], 1e3 * ys[:, 4], 'o-', ms=3, label=n)
        ax[0].set_xlabel('x - x0 [mm]'); ax[0].set_ylabel('ICP x - ground truth [mm]'); ax[0].legend(ncol=3); ax[0].grid(alpha=.3)
        ax[1].set_xlabel('y [mm]'); ax[1].set_ylabel('ICP y - ground truth [mm]'); ax[1].grid(alpha=.3)
        fig.tight_layout()
        os.makedirs(os.path.join(here, 'results'), exist_ok=True)
        fig.savefig(os.path.join(here, 'results', f'{a.bag}_bias.pdf'))
    except Exception as e:  # noqa: BLE001
        out.append(f'(plot failed: {e})')
elif has_gt:                                                                  # ---------------- closed-loop run
    out += ['## Estimate error vs ground truth in the metric window (closed loop, recorded motion)', '']
    G = data[names[0]]['gt']
    sp = G[:, 4]
    t_belt = G[np.argmax(sp > 0.05), 0]
    v0 = sp[(G[:, 0] > t_belt) & (G[:, 0] < t_belt + 6)].max()
    t_meas = t_belt + v0 / 0.5 + 3.0
    out += [f'belt starts at {t_belt:.1f} s (bag time), v0 = {v0:.2f} m/s, window from {t_meas:.1f} s', '',
            '| variant | ICP x bias / std / RMS [mm] | ICP y bias / std / RMS [mm] | EKF x bias / std / RMS [mm] | EKF y bias / std / RMS [mm] | EKF yaw RMS [mrad] |', '|---|---|---|---|---|---|']
    for n in names:
        L, Gl = data[n]['lidar'], data[n]['gt_at_lidar']
        E, Ge = data[n]['est'], data[n]['gt_at_est']
        sl = (L[:, 0] >= t_meas) & (L[:, 4] > 0.5)
        se = (E[:, 0] >= t_meas) & (E[:, 4] > 0.5)
        cells = []
        for arr, g, s, k in ((L, Gl, sl, 1), (L, Gl, sl, 2), (E, Ge, se, 1), (E, Ge, se, 2)):
            e = 1e3 * (arr[s, k] - g[s, k - 1])
            cells.append(f'{e.mean():+.1f} / {e.std():.1f} / {np.sqrt((e ** 2).mean()):.1f}')
        ey = 1e3 * (E[se, 3] - Ge[se, 2])
        out.append(f'| {n} | ' + ' | '.join(cells) + f' | {np.sqrt((ey ** 2).mean()):.2f} |')
out += ['', '## Timing', ''] + timing_table()
os.makedirs(os.path.join(here, 'results'), exist_ok=True)
open(os.path.join(here, 'results', f'{a.bag}.md'), 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
