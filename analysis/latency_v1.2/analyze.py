#!/usr/bin/env python3
"""Per-hop command-path latency from probe.py recordings (sim time).  usage: analyze.py A.npz [B.npz ...]  (also writes latency_hops.md)
hops: estimate age at use = controller stamp - stamp of the newest estimate that had reached the probe; controller -> supervisor output = first
supervisor stamp >= controller stamp; supervisor -> twist_mux out = arrival - stamp; twist_mux out -> platform controller update = first
cmd_vel_out stamp after the arrival (ros2_control, 50 Hz)."""
import sys
import numpy as np

out = ['| run | hop | n | mean [ms] | std [ms] | min [ms] | max [ms] |', '|---|---|---|---|---|---|---|']


def row(run, name, x):
    x = 1e3 * np.asarray(x)
    out.append(f'| {run} | {name} | {len(x)} | {x.mean():.1f} | {x.std():.1f} | {x.min():.1f} | {x.max():.1f} |')


for f in sys.argv[1:]:
    d = np.load(f)
    run = f.split('probe_')[-1][:-4]
    src = d['ora'] if 'oracle' in run else d['est']
    raw, sup, mux, plat = d['raw'], d['sup'], d['mux'], d['plat']
    raw = raw[raw[:, 1] > 0]
    t0, t1 = raw[0, 1] + 3, raw[-1, 1] - 1                           # drop teach / start-up
    age, h2, h3, h4, tot = [], [], [], [], []
    for _, tc, _ in raw:
        if not t0 < tc < t1:
            continue
        i = np.searchsorted(src[:, 0], tc, side='right') - 1           # newest estimate that arrived at the probe by tc
        if i >= 0:
            age.append(tc - src[i, 1])
        j = np.searchsorted(sup[:, 1], tc - 1e-6)
        if j >= len(sup):
            continue
        ts = sup[j, 1]
        h2.append(ts - tc)
        k = np.searchsorted(mux[:, 1], ts - 1e-6)
        if k >= len(mux):
            continue
        arr = mux[k, 0]
        h3.append(arr - ts)
        p = np.searchsorted(plat[:, 1], arr)
        if p < len(plat):
            h4.append(plat[p, 1] - arr)
            tot.append(plat[p, 1] - tc)
    row(run, 'estimate stamp -> controller step', age)
    row(run, 'controller -> supervisor output (stamp of first supervisor tick >= controller tick; misleading, see next row)', h2)
    # content-based: which controller command does each supervisor output carry?  (distinct values only: v changes between cycles)
    eff, cyc = [], []
    for ts, _, v in [(a[1], 0, a[2]) for a in sup if t0 < a[1] < t1]:
        m = np.where(np.abs(raw[:, 2] - v) < 1e-12)[0]
        m = [i for i in m if 0 <= ts - raw[i, 1] < 0.1]
        prev_differs = len(m) == 1 and np.abs(raw[:, 2] - raw[m[0], 2]).min() >= 0 and (m[0] > 0 and abs(raw[m[0], 2] - raw[m[0] - 1, 2]) > 1e-9)
        if prev_differs:
            eff.append(ts - raw[m[0], 1])
    row(run, 'controller -> supervisor output, content-based (cycles where v changed)', eff)
    e = np.array(eff) * 1e3
    out.append(f'| {run} | content-based histogram (0-5 / 5-15 / 15-25 / >25 ms) | {len(e)} | {np.sum(e<5)} | {np.sum((e>=5)&(e<15))} | {np.sum((e>=15)&(e<25))} | {np.sum(e>=25)} |')
    row(run, 'supervisor -> twist_mux out', h3)
    row(run, 'twist_mux out -> platform controller update', h4)
    row(run, 'controller -> platform update (sum)', tot)
    row(run, 'estimate stamp -> platform update (sum)', np.array(age[:len(tot)]) + np.array(tot[:len(age)]) if len(age) == len(tot) else [np.nan])
    r = np.array(h2) * 1e3
    out.append(f'| {run} | supervisor hop histogram (0-5 / 5-15 / 15-25 / >25 ms) | {len(r)} | {np.sum(r<5)} | {np.sum((r>=5)&(r<15))} | {np.sum((r>=15)&(r<25))} | {np.sum(r>=25)} |')
    t = raw[(raw[:, 1] > t0) & (raw[:, 1] < t1), 1]
    row(run, 'controller period', np.diff(t))
    s = sup[(sup[:, 1] > t0) & (sup[:, 1] < t1), 1]
    ph = (s - t[0]) % 0.02
    out.append(f'| {run} | supervisor tick phase vs first controller tick mod 20 ms: mean / std [ms] | {len(s)} | {1e3*ph.mean():.2f} | {1e3*ph.std():.2f} | | |')
open('latency_hops.md', 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
