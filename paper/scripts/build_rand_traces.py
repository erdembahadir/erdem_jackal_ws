#!/usr/bin/env python3
"""Time series of the three random-speed runs rand_{pid,smc,adrc}_r1 (13 Nov, one run per controller) for Fig. 5(b): console speed (FTMS /treadmill/state speed, the
console set point as displayed) and x error (estimate x minus the setpoint 0.03 m), from 5 s before the first speed change to 10 s after the last one (the window of
rand_split in build_dataset.py), decimated to 0.1 s. Writes paper/data/rand_traces.csv. Needs ROS 2 (rosbag2_py) and the robot_copy_20261113 bags."""
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'analysis', 'robot_bringup'))
import quicklook as ql  # noqa: E402

DATA = os.path.join(HERE, '..', 'data')
SP_X = 0.03
DT = 0.1


def main():
    runs = [r for r in csv.DictReader(open(os.path.join(DATA, 'runs.csv'))) if r['kind'] == 'rand' and r['label'] in ('rand_pid_r1', 'rand_smc_r1', 'rand_adrc_r1')]
    out = []
    for r in runs:
        d, cnt, t0, dur = ql.read(os.path.expanduser(f"~/erdem_jackal_data/{r['bag']}"))
        st = d['/treadmill/state']
        ts = np.array([t - t0 for t, _ in st]); tg = np.array([m.speed_target for _, m in st]); sp = np.array([m.speed for _, m in st])
        ch = ql.speed_changes(ts, tg)
        on = ts[sp > 0.05]
        wa, wb = ch[0][0] - 5.0, min(ch[-1][1] + 10.0, on[-1])
        es = d['/treadmill/estimate']; te = np.array([t - t0 for t, _ in es]); x = 1e3 * (np.array([m.x for _, m in es]) - SP_X)
        g = np.arange(wa, wb, DT)
        xi = np.interp(g, te, x); si = np.interp(g, ts, 3.6 * sp); ti = np.interp(g, ts, 3.6 * tg)
        for a, b, c, e in zip(g - wa, si, xi, ti):
            out.append({'label': r['label'], 'controller': r['controller'], 't_s': round(a, 2), 'console_kmh': round(b, 3), 'x_err_mm': round(c, 3), 'target_kmh': round(e, 3)})
        print(r['label'], f'window {wa:.1f}..{wb:.1f} s, {len(g)} points, console {si.min():.2f}..{si.max():.2f} km/h, x err {xi.min():.1f}..{xi.max():.1f} mm')
    with open(os.path.join(DATA, 'rand_traces.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)


if __name__ == '__main__':
    main()
