#!/usr/bin/env python3
"""Item 6: inventory of every hardware run (S1 = 11 Nov, S2 = 13 Nov, 18 Nov): date, controller and parameters, experiment, belt console / true speed, camera, impacts, analyses that include it, exclusions.
Reads extract_runs.csv / extract_impacts.csv (extract_runs.py), paper/data/runs.csv. Output: hardware_runs.csv"""
import csv, re
import numpy as np
X = list(csv.DictReader(open('extract_runs.csv'))); DET = {r['bag']: {'impacts': []} for r in X}
for r in csv.DictReader(open('extract_impacts.csv')): DET[r.pop('bag')]['impacts'].append({k: (float(v) if k not in ('events',) and v != '' else v) for k, v in r.items()})
PR = {r['label']: r for r in csv.DictReader(open('../../paper/data/runs.csv'))}
BH = list(csv.DictReader(open('../../paper/data/box_hits.csv'))); CAM18 = {r['run']: r for r in csv.DictReader(open('cam_box18.csv'))}
fl = lambda x: float(x) if x not in ('', None) else np.nan
SESSION = {'2026-11-11': 'S1', '2026-11-13': 'S2', '2026-11-18': '18 Nov'}
# last bag of a label wins (paper/scripts/build_dataset.py); earlier bags of the same label are false starts
last = {}
for r in X: last[(r['date'], r['label'])] = r['bag']
def kind(l):
    for p, k in (('smoke', 'smoke'), ('proto', 'protocol (belt start, steps, stop)'), ('box_', 'box (early test)'), ('box25', 'box 25 mm'), ('fast', 'belt start 1.5 km/h'), ('rand', 'random belt speed'), ('cal_static', 'static camera check'),
                 ('yaw_ol', 'open-loop yaw steps'), ('drift', 'drift test (no box)')):
        if l.startswith(p): return k
    return 'other'
def params(r):
    l = r['label']; c = r.get('controller', ''); wn = fl(r.get('law_wn_fit')); z = fl(r.get('law_zeta_fit')); d = r['date']
    if not c: return '', ''
    if c == 'smc': return 'SMC lam_x 0.5 K_x 1.476, lam_y 0.7 K_w 1.19 (ms_rule defaults)', 'defaults of the controller node; not logged'
    if c == 'adrc':
        if l.startswith('drift_D'): return 'ADRC wc_x 0.18 wo_x 1.44, wc_y 0.2262, wo_y 0 (ESO off)', 'lab sheet; wo_y 0 evidenced by i_y (z2l) = 0 in the log'
        return 'ADRC wc_x 0.18 wo_x 1.44, wc_y 0.2262, wo_y 1.131', ('lab sheet; z2l non-zero in the log' if d == '2026-11-18' else 'defaults of the controller node; not logged')
    base = 'robot baseline PID (profile robot)' if 'pidbase' in l else 'tuned PID (kp_x 2.5824, kd_x 0.1826, D on measurement)'
    ki = 'ki_y 0.01' if l.startswith('drift_B') else 'ki_y 0'
    lat = f'lateral wn {wn:.3f} zeta {z:.2f} (fit of logged p_yaw, p_y)' if np.isfinite(wn) else 'lateral law not fitted'
    return f'{base}; {lat}; {ki}', 'law fit from the log (p_yaw, p_y); ki_y from the lab sheet / i_y in the log'
def speed(r):
    c = fl(r.get('console_kmh_median')); t = np.nan
    if np.isfinite(c): t = (-57.1 + 1.0936 * c / 3.6 * 1e3) / 1e3
    return c, t
# analyses
AN = {'P': 'paper dataset runs.csv (figures / tables, 11 + 13 Nov)', 'B': 'box fault-rate / hit comparison (13 + 18 Nov)', 'D': '18 Nov drift analysis and extrapolation', 'T': 'lidar offset refit (8 runs)',
      'L': 'lateral steady-state check (steady_lateral_windows)', 'C': '18 Nov static camera check', 'O': '18 Nov open-loop yaw steps', 'Y': 'yaw / reference check (round c item 2)', 'Q': 'timing budget per-run medians (round c item 3)'}
inv = []
lat_runs = {r['label'] for r in csv.DictReader(open('../review_checks/steady_lateral_windows.csv'))}
refit = {'run_20261111_130633_proto_pid_10_r1', 'run_20261111_131425_proto_smc_10_r1', 'run_20261111_132157_proto_adrc_10_r1', 'run_20261113_170203_fast15_adrc_r1', 'run_20261113_172510_fast15_pid_r1', 'run_20261113_172939_fast15_smc_r1'}
for r in X:
    l = r['label']; d = r['date']; ses = SESSION[d]; inc = []; why = []
    is_last = last[(d, l)] == r['bag']
    if not is_last: why.append('false start / earlier bag of the same label (a later bag exists)')
    if l.startswith('smoke'): why.append('smoke test before the protocol (not in the paper dataset)')
    if l == 'box_pid_r1': why.append('early box test 11 Nov (excluded from runs.csv; box on the right side, different reference)')
    if d != '2026-11-18' and is_last and not l.startswith(('smoke', 'box_pid_r1')): inc.append('P')
    if l.startswith('box25') and is_last and d != '2026-11-11': inc.append('B')
    if l == 'box25_pid_r1': why.append('S1 box run: not in the box comparison (S1 box right-side drop, superseded by the 13 Nov protocol; 5 impacts, 1 fault)')
    if l.startswith('drift'): inc.append('D')
    if l.startswith('drift_C_r1'): why.append('no OAK-D recording (camera columns of the drift table empty)')
    if l == 'cal_static3': inc.append('C'); why.append('lidar poses missing 75.6-399.8 s (localizer stopped publishing); only 6 plateaus with lidar')
    if l == 'yaw_ol_r1': inc.append('O'); why.append('belt stopped; command topic holds last value 0.5 s (effective step 1.5 s)')
    if l in lat_runs and is_last: inc.append('L')
    if r['bag'].split('/')[-1] in refit: inc.append('T')
    if l.startswith('rand') and is_last: why.append('excl. T: not in the lidar offset refit (too few windows with corr >= 0.5; rand_pid_r1 at the search edge)')
    if r.get('yaw_mean_deg') and is_last: inc.append('Y')
    if r.get('age_med_ms') and float(r.get('n_lidar_pose', 0)) > 300 and not l.startswith('smoke') and is_last: inc.append('Q')
    c, t = speed(r); ps, src = params(r); pr = PR.get(l, {})
    note_speed = ''
    if not np.isfinite(c) and is_last and pr.get('belt_kmh'):
        r = dict(r); r['console_kmh_median'] = pr['belt_kmh']; c, t = speed(r); note_speed = 'console speed from the protocol (FTMS state not recorded in this bag)'
    rk = ''
    if l.startswith('rand') and pr: rk = f"{float(pr['rand_kmh_min']):.1f}-{float(pr['rand_kmh_max']):.1f}" if pr.get('rand_kmh_min') else ''
    ev = DET[r['bag']]['impacts']
    inv.append(dict(session=ses, date=d, time_utc=r['time_utc'], label=l, bag=r['bag'], duration_s=r['dur_s'], experiment=kind(l), controller=r.get('controller', ''), controller_params=ps, params_source=src,
                    belt_console_kmh=r.get('console_kmh_median', ''), belt_console_range_kmh=rk, belt_true_speed_mps=f'{t:.3f}' if np.isfinite(t) else '', belt_true_speed_note=('-57.1 mm/s + 1.0936 x console (18 Nov tape-loop fit, applied to all days)' + ('; ' + note_speed if note_speed else '')) if np.isfinite(t) else '',
                    ekf_belt_speed_mps=r.get('vb_est_mps', ''), camera='yes' if (r['camera'] == '1' and is_last) else 'no', impacts=r['n_impacts'], supervisor_events=r['sup_events'], fault=r['fault_any'],
                    analyses=' '.join(inc), excluded_because='; '.join(why)))
with open('hardware_runs.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(inv[0])); w.writeheader(); w.writerows(inv)
print(f'hardware_runs.csv: {len(inv)} bags, ' + ', '.join(f'{k} {sum(1 for i in inv if i["session"] == k)}' for k in ('S1', 'S2', '18 Nov')))
