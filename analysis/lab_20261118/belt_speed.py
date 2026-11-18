#!/usr/bin/env python3
"""Item 5: true belt speed from tape loop length / revolution time (stopwatch, 18 Nov), linear fit vs console speed, ratio to the EKF belt speed."""
import numpy as np
LOOP = 2.90                         # m (tape)
REV = {1.0: [11.65, 11.78, 11.80, 11.76, 11.71], 1.5: [7.30, 7.26, 7.30, 7.28, 7.30], 2.0: [5.25, 5.25, 5.26, 5.30]}
EKF = {1.0: (0.2690, 'drift runs 18 Nov, steady EKF belt_speed, 8 runs'), 1.5: (1.5905 / 3.6, '13 Nov fast15 runs, EKF 1.5905 km/h (review_checks_20261118.md item 5)')}
c, v, se = [], [], []
print('console km/h | console m/s | mean rev time s (sd, n) | true speed m/s (+-se) | true / console | EKF m/s | EKF / true')
for k, ts in REV.items():
    ts = np.array(ts); T = ts.mean(); sd = ts.std(ddof=1); vt = LOOP / T; s = vt * sd / np.sqrt(len(ts)) / T
    cm = k / 3.6; c.append(cm); v.append(vt); se.append(s)
    e = EKF.get(k)
    print(f'{k:5.1f} | {cm:.4f} | {T:.3f} ({sd:.3f}, {len(ts)}) | {vt:.4f} +-{s:.4f} | {vt/cm:.4f} | ' + (f'{e[0]:.4f} | {e[0]/vt:.3f}  ({e[1]})' if e else 'no EKF data'))
c, v = np.array(c), np.array(v)
b, a = np.polyfit(c, v, 1); res = v - (a + b * c)
print(f'linear fit true = {a*1e3:+.1f} mm/s + {b:.4f} x console (residuals mm/s {np.round(res*1e3,2)}); proportional fit slope {np.sum(c*v)/np.sum(c*c):.4f}')
print(f'implied loop length if the belt ran at the console speed: {[round(LOOP / (LOOP / np.mean(REV[k]) / (k/3.6)) , 2) for k in REV]} m (13 Nov used 3.29 m from 11.85 s x 0.2778)')
print('implied EKF wheel scale (true belt / EKF belt speed) at 1.0:', round(0.2472 / 0.2690, 3), ' at 1.5:', round(v[1] / EKF[1.5][0], 3))
