"""Real belt acceleration from an FTMS logger CSV in which the operator changed the speed on the treadmill console.

  ros2 run erdem_treadmill_ftms belt_accel ~/erdem_jackal_data/ftms/ftms_<time>.csv [--min-step 0.1]

Finds the speed changes (plateau -> ramp -> plateau) and fits a line to the middle 10..90 % of each ramp; prints
every ramp and the median acceleration / deceleration in m/s^2 (the sim ramp is `speed.ramp` in treadmill.yaml,
0.5 m/s^2 at present).  The FTMS speed resolution is 0.01 km/h; the notification rate limits the time resolution.
"""
import argparse
import csv

import numpy as np


def load(path):
    t, v = [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                s = float(row['speed_kmh'])
            except (TypeError, ValueError):
                continue
            t.append(float(row['t_mono']))
            v.append(s / 3.6)
    return np.array(t), np.array(v)


def find_ramps(t, v, min_step=0.1):
    """[(t_start, t_end, v_from, v_to, accel, coarse)] for each change of at least min_step m/s.

    A ramp is a maximal run of samples where the speed keeps moving in one direction (one repeated sample does not
    end it when the trend continues after it)."""
    ramps = []
    n = len(v)
    i = 0
    while i < n - 1:
        if abs(v[i + 1] - v[i]) < 1e-9:
            i += 1
            continue
        sign = np.sign(v[i + 1] - v[i])
        j = i + 1
        while j < n - 1 and (np.sign(v[j + 1] - v[j]) == sign or
                             (abs(v[j + 1] - v[j]) < 1e-9 and j + 2 < n and np.sign(v[j + 2] - v[j]) == sign)):
            j += 1
        dv = v[j] - v[i]
        if abs(dv) >= min_step:
            lo, hi = v[i] + 0.1 * dv, v[i] + 0.9 * dv
            sel = np.arange(i, j + 1)
            inner = sel[(np.sign(dv) * (v[sel] - lo) >= 0) & (np.sign(dv) * (hi - v[sel]) >= 0)]
            coarse = not (len(inner) >= 3 and t[inner[-1]] > t[inner[0]])
            if not coarse:
                a = np.polyfit(t[inner], v[inner], 1)[0]
            else:                                    # too few samples on the ramp: lower bound over the whole change
                a = dv / max(t[j] - t[i], 1e-6)
            ramps.append((t[i], t[j], v[i], v[j], float(a), coarse))
        i = j
    return ramps


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('csv')
    ap.add_argument('--min-step', type=float, default=0.1, help='smallest speed change considered [m/s]')
    a = ap.parse_args(argv)
    t, v = load(a.csv)
    if len(t) < 3:
        print('no speed samples')
        return 1
    print(f'{len(t)} samples over {t[-1] - t[0]:.1f} s ({(len(t) - 1) / (t[-1] - t[0]):.1f} Hz)')
    ramps = find_ramps(t, v, a.min_step)
    for t0, t1, v0, v1, acc, coarse in ramps:
        note = '  (coarse: < 3 samples on the ramp, |a| is a lower bound)' if coarse else ''
        print(f'  t {t0 - t[0]:7.2f} .. {t1 - t[0]:7.2f} s: {v0:.2f} -> {v1:.2f} m/s, {acc:+.3f} m/s^2{note}')
    up = [r[4] for r in ramps if r[4] > 0]
    down = [r[4] for r in ramps if r[4] < 0]
    if up:
        print(f'acceleration: median {np.median(up):.3f} m/s^2 ({len(up)} ramps)')
    if down:
        print(f'deceleration: median {np.median(down):.3f} m/s^2 ({len(down)} ramps)')
    if not ramps:
        print('no speed change found')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
