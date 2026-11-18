#!/usr/bin/env python3
"""Item 2: dy vs reference misalignment. Reads extract_runs.csv / extract_impacts.csv (steady-window mean yaw / y per run, impacts) and recomputes the 18 Nov drift statistics with lab_20261118/drift.py.
 (a) per drift run: vb*sin(mean yaw) [mm/s] against the independently fitted dy = dy/dt(y) - vb*sin(yaw)  (dy fitted from y' = vb sin(yaw) + dy over the window: slope of y, mean yaw),
     and dy = -vb*yaw (the steady-state identity used in lab_20261118 item 3);
 (b) hold yaw (mean yaw in the pre-event steady window) per run and per reference cloud: 11 Nov cloud (11 + 13 Nov runs, 18 Nov until the 15:31 capture), the 18 Nov captures 15:31 (7599 pts, drift runs, pidslow08 / 10, not on disk),
     16:14:33 (7673 pts) and 16:14:54 (7541 pts, on disk; adrc_r5);
 (c) prediction of the hold yaw of the 18 Nov reference from the ICP rotation between the saved clouds (refaxis_icp.py).
Output: yaw_vs_reference.csv, yaw_vs_reference.txt"""
import csv, sys, os
import numpy as np
RUNS = list(csv.DictReader(open('extract_runs.csv')))
def f(r, k):
    try: return float(r[k])
    except Exception: return np.nan
txt = []; P = lambda s: (print(s), txt.append(s))
# (a) drift runs: values from lab_20261118/data/drift_results.pkl (EKF stats: (mean, slope per s, sd, f, amp) in mm)
HERE = os.getcwd(); os.chdir('../lab_20261118'); sys.path.insert(0, '.')
import drift as D                                    # same code and windows as lab_20261118 item 3 (nothing written there: only D.run() is called)
res = [D.run(*r_) for r_ in D.RUNS]
os.chdir(HERE)
P('# (a) drift runs: kinematic closure vb*sin(yaw) + dy = y\'')
P('run    | yaw_deg | vb*sin(yaw) mm/s | y slope mm/s | dy_fit = slope - vb sin(yaw) mm/s | dy_identity = -vb sin(yaw) | camera-free? ')
rows = []
for o in res:
    yaw = np.radians(o['yaw_est_deg']); vb = o['vb']; sl = o['est'][1]   # mm/s (drift.py stats(): polyfit slope per s of y in mm)
    vsin = 1e3 * vb * np.sin(yaw); dyfit = sl - vsin
    rows.append(dict(run=o['label'], yaw_deg=round(o['yaw_est_deg'], 3), vb_sin_yaw_mms=round(vsin, 3), y_slope_mms=round(sl, 4), dy_fit_mms=round(dyfit, 3), dy_identity_mms=round(-vsin, 3), y_mean_mm=round(o['est'][0], 2)))
    P(f"{o['label']:11s} {o['yaw_est_deg']:+.3f}  {vsin:+.3f}  {sl:+.4f}  {dyfit:+.3f}  {-vsin:+.3f}")
P('  (the slope term is 0.0-0.14 mm/s, i.e. dy_fit equals -vb sin(yaw) to that precision: kinematic closure holds, the 0.24 deg and dy = +1.1 mm/s are the same fact; they cannot test each other)')
# (b) hold yaw per run
P('\n# (b) hold yaw (mean EKF yaw, pre-event steady window) per run, by reference')
def ref_of(r):
    d, t = r['date'], r['time_utc']
    if d in ('2026-11-11', '2026-11-13'): return 'R11 (11 Nov cloud, 8057 pts; captured 11 Nov)'
    if t < '15:31:37': return 'R11 (11 Nov cloud, loaded 18 Nov 14:09 and 15:30)'
    if t < '16:14:33': return 'R18a (captured 15:31:37, 7599 pts; not on disk)'
    return 'R18c (captured 16:14:54, 7541 pts; the saved file)'
out = []
for r in RUNS:
    if not r.get('yaw_mean_deg'): continue
    if r['label'].startswith(('smoke', 'cal_', 'yaw_ol', 'rand', 'fast')) and r['date'] != '2026-11-18': pass
    out.append(dict(date=r['date'], time=r['time_utc'], label=r['label'], controller=r.get('controller', ''), console_kmh=r.get('console_kmh_median', ''), vb_est_mps=r.get('vb_est_mps', ''), reference=ref_of(r),
                    yaw_mean_deg=r['yaw_mean_deg'], y_mean_mm=r['y_mean_mm'], window_s=r.get('pre_window_s', '')))
for o in out: P(f"{o['date']} {o['time']} {o['label']:22s} {o['controller']:5s} {o['console_kmh']:>5s} km/h  yaw {float(o['yaw_mean_deg']):+.3f}  y {float(o['y_mean_mm']):+6.2f}  win {o['window_s']:>5s}s  {o['reference'][:3]}")
# box pre-impact yaw (18 Nov and 13 Nov) from the impact detail
det = {r['bag']: {'impacts': []} for r in RUNS}
for r_ in csv.DictReader(open('extract_impacts.csv')): det[r_.pop('bag')]['impacts'].append({k: (float(v) if k != 'events' and v != '' else v) for k, v in r_.items()})
boxrows = []
for r in RUNS:
    for im in det[r['bag']]['impacts']:
        boxrows.append(dict(date=r['date'], time=r['time_utc'], label=r['label'], n=im['n'], yaw_pre=im['yaw_pre_deg'], y_pre=im['y_pre_mm'], reference=ref_of(r)))
P('\n# box pre-impact yaw by reference (first impact of each run)')
for b in boxrows:
    if b['n'] == 1: P(f"{b['date']} {b['time']} {b['label']:22s} yaw_pre {b['yaw_pre']:+.3f}  y_pre {b['y_pre']:+6.2f}  {b['reference'][:3]}")
def grp(sel, key):
    v = [float(o[key]) for o in out if sel(o)]; return np.mean(v), np.std(v), len(v)
# (c) summary and ICP prediction
icp = 0.525
m11, s11, n11 = np.mean([float(o['yaw_mean_deg']) for o in out if o['reference'][:3] == 'R11' and o['controller'] in ('pid', 'smc', 'adrc', 'pidbase') and o['console_kmh'] in ('1.0', '1')] or [np.nan]), 0, 0
P('\n# (c) ICP rotation between the saved clouds: 18 Nov cloud -> 11 Nov cloud +%.3f deg (refaxis_icp.py): the 18 Nov frame x axis is rotated +%.3f deg w.r.t. the 11 Nov one,' % (icp, icp))
P('  so the belt axis (fixed in the room) is at an angle smaller by %.3f deg in the 18 Nov frame: hold yaw(R18) = hold yaw(R11) - %.3f deg.' % (icp, icp))
with open('yaw_vs_reference.csv', 'w', newline='') as fo:
    w = csv.DictWriter(fo, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
with open('yaw_vs_reference_drift.csv', 'w', newline='') as fo:
    w = csv.DictWriter(fo, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
with open('yaw_vs_reference_box.csv', 'w', newline='') as fo:
    w = csv.DictWriter(fo, fieldnames=list(boxrows[0])); w.writeheader(); w.writerows(boxrows)
open('yaw_vs_reference.txt', 'w').write('\n'.join(txt) + '\n')
