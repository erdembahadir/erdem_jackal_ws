#!/usr/bin/env python3
"""Merged hardware run dataset for the paper (rebuild from the robot copies on the PC; no hand-entered numbers).

    source /opt/ros/jazzy/setup.bash; source ~/erdem_jackal_ws/install/setup.bash
    python3 paper/scripts/build_dataset.py            # -> paper/data/runs.csv, box_hits.csv, ysteps.csv, plant_id.csv, sim_pareto.csv, sim_lag.csv

Sources: ~/erdem_jackal_data/robot_copy_20261111 and _20261113 (bags + the robot's quick-look files), analysis/disturbance/box_hits_20261113.py (box hits, hit-based timing),
analysis/lateral/results (y steps, identified plant), treadmill_matlab design results (sim Pareto, lag sweep). One row per run (the last bag of a repeated label; false starts dropped).
"""
import csv
import glob
import os
import re
import shutil
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS = os.path.dirname(ROOT)
DATA = os.path.join(ROOT, 'data')
sys.path.insert(0, os.path.join(WS, 'analysis', 'disturbance'))
sys.path.insert(0, os.path.join(WS, 'analysis', 'robot_bringup'))
DAYS = {'robot_copy_20261111': '2026-11-11', 'robot_copy_20261113': '2026-11-13'}
MATLAB = os.path.expanduser('~/treadmill_matlab')


def runs_on_disk():
    out = {}
    for d, day in DAYS.items():
        for g in sorted(glob.glob(os.path.expanduser(f'~/erdem_jackal_data/{d}/bags/run_*'))):
            if os.path.isdir(g) and os.path.isfile(os.path.join(g, 'metadata.yaml')):
                lab = '_'.join(os.path.basename(g).split('_')[3:])
                if lab.startswith(('smoke', 'box_pid_r1')):
                    continue
                out[(day, lab)] = g                     # sorted: the last bag of a label wins
    return out


def kind_ctrl(lab):
    kind = 'protocol' if lab.startswith('proto') else 'fast' if lab.startswith('fast') else 'rand' if lab.startswith('rand') else 'box' if lab.startswith('box') else 'other'
    for c in ('pidslow', 'pidbase', 'adrc', 'smc', 'pid'):
        if f'_{c}_' in f'_{lab}_':
            return kind, c
    return kind, '?'


def quicklook(path):
    f = path + '.quicklook.txt'
    if not os.path.isfile(f):
        return {}
    t = open(f).read()
    g = lambda p, cast=float: (cast(re.search(p, t).group(1)) if re.search(p, t) else np.nan)
    q = {'battery_start_v': g(r'battery: start ([\d.]+) V'), 'battery_end_v': g(r'end ([\d.]+) V \('), 'bs_x_peak_mm_ql': g(r'belt-start x peak ([+-][\d.]+) mm'),
         'steady_vcmd_std_mms': g(r'steady v_cmd std ([\d.]+) mm/s'), 'latency_p95_ms': g(r'localizer latency_ms p95 all ([\d.]+)'),
         'vcmd_max_mps': g(r'\|v_cmd\| max ([\d.]+) m/s')}
    q['belt_speed_est_mps'] = g(r'belt-speed estimate, steady: mean ([\d.]+) std') / 1e3
    q['belt_speed_ftms_mps'] = g(r'FTMS mean ([\d.]+) mm/s') / 1e3
    m = re.search(r'/treadmill/lidar_pose\s+([\d.]+)\s+([\d.]+)\s+[\d.]+\s+[\d.]+(.*)', t)
    q['pose_age_med_ms'], q['pose_age_p95_ms'] = (float(m.group(1)), float(m.group(2))) if m else (np.nan, np.nan)
    q['pose_age_flag'] = ('CHECK' if m and 'OUTSIDE' in m.group(3) else 'ok') if m else ''
    ev = re.search(r'supervisor events (\d+):(.*)', t)
    q['sup_events'] = int(ev.group(1)) if ev else np.nan
    q['fault_any'] = int(bool(re.search(r'(estop|fault_track|fault_walk|fault_stopped),', ev.group(2)))) if ev else np.nan
    rs = re.search(r'RANDOM SPEED: (\d+) changes \((.*?) km/h\), window [\d.]+-[\d.]+ s \(([\d.]+) s\): x error RMS ([\d.]+) mm, peak ([+-][\d.]+) mm', t)
    if rs:
        lv = [float(x) for p in rs.group(2).split() for x in p.split('>')]
        q.update(rand_changes=int(rs.group(1)), rand_kmh_min=min(lv), rand_kmh_max=max(lv), rand_window_s=float(rs.group(3)), rand_x_rms_mm=float(rs.group(4)), rand_x_peak_mm=float(rs.group(5)))
        vs = re.search(r'RANDOM SPEED.*v_cmd std ([\d.]+) mm/s', t)
        q['rand_vcmd_std_mms'] = float(vs.group(1)) if vs else np.nan
    return q


def protocol(path):
    from erdem_treadmill_tools import protocol_metrics as pm
    try:
        D, info = pm.read_bag(path, 1.9)
        m = pm.metrics(D)
    except Exception as e:                                    # noqa: BLE001
        return {'protocol_error': str(e)[:60]}
    sp_t = np.asarray(D['sp_t']); ct = np.asarray(D['cmd_t']); v = np.asarray(D['v'])
    k = (ct >= sp_t[1] - pm.STEADY_LEN) & (ct < sp_t[1])
    m['vcmd_std_steady_mms'] = 1e3 * float(np.std(v[k]))          # same definition as the sim (pt_sim_result.m): std of v_cmd in the 20 s before the first step
    keep = ('vcmd_std_steady_mms', 'ss_x_rms_mm', 'ss_y_rms_mm', 'bs_x_peak_mm', 'bs_x_settle_s', 'x_out_overshoot_pct', 'x_out_settle_s', 'x_back_overshoot_pct', 'y_out_overshoot_pct', 'y_back_overshoot_pct',
            'stop_x_peak_mm', 'eff_v_rms_mms', 'eff_w_rms_mrads', 'tv_v_mms2', 'tv_w_mrads2', 'sat_a_pct')
    return {k: m[k] for k in keep}


RAND_CAP_KMH = 2.5


def rand_split(path, cap_kmh=RAND_CAP_KMH, after=10.0, sp_x=0.03):
    """Random-speed run: x error (estimate) and v_cmd over the speed-change window (first change .. last change + 10 s, as the quick-look), split into the part
    with the console target <= cap_kmh and the part above it (target > cap, plus the 10 s after each such stretch: the transient back belongs to it)."""
    import quicklook as ql
    d, cnt, t0, dur = ql.read(path)
    st = d['/treadmill/state']
    ts = np.array([t - t0 for t, _ in st]); tg = np.array([m.speed_target for _, m in st]); sp = np.array([m.speed for _, m in st])
    ch = ql.speed_changes(ts, tg)
    if not ch:
        return {}
    on = ts[sp > 0.05]
    wa, wb = ch[0][0], min(ch[-1][1] + 10.0, on[-1])
    es = d['/treadmill/estimate']; te = np.array([t - t0 for t, _ in es]); x = 1e3 * (np.array([m.x for _, m in es]) - sp_x)
    cm = d[f'{ql.NS}/cmd_vel']; tc = np.array([t - t0 for t, _ in cm]); v = np.array([m.twist.linear.x for _, m in cm])
    hi = tg > cap_kmh / 3.6 + 1e-3
    def mask(t):
        m = np.zeros(len(t), bool)
        k = np.flatnonzero(np.diff(np.r_[0, hi.astype(int), 0]))
        for a, b in zip(k[::2], k[1::2]):
            t_a = ts[a]; t_b = ts[b] if b < len(ts) else ts[-1]
            m |= (t >= t_a) & (t <= t_b + after)
        return m
    out = {}
    for name, sel in (('le', lambda t: ~mask(t)), ('gt', mask)):
        kx = (te >= wa) & (te <= wb) & sel(te); kc = (tc >= wa) & (tc <= wb) & sel(tc)
        if kx.sum() > 20:
            out[f'rand_{name}{int(cap_kmh * 10)}_s'] = float(kx.sum() * np.median(np.diff(te)))
            out[f'rand_{name}{int(cap_kmh * 10)}_x_rms_mm'] = float(np.sqrt(np.mean(x[kx] ** 2)))
            out[f'rand_{name}{int(cap_kmh * 10)}_x_peak_mm'] = float(x[kx][np.argmax(np.abs(x[kx]))])
            out[f'rand_{name}{int(cap_kmh * 10)}_vcmd_std_mms'] = 1e3 * float(np.std(v[kc])) if kc.sum() > 20 else np.nan
    out['rand_kmh_max_target'] = float(3.6 * tg.max())
    return out


def zed_state(day, hhmm):
    if day != '2026-11-13':
        return 'off (runtime)'
    return 'off (runtime)' if hhmm < '182600' else 'ON (after reboot)'


def write(path, rows):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
        for r in rows:
            w.writerow({k: ('' if (isinstance(v, float) and np.isnan(v)) else (f'{v:.6g}' if isinstance(v, float) else v)) for k, v in r.items()})


def main():
    os.makedirs(DATA, exist_ok=True)
    os.environ.setdefault('BOX_NO_VIDEO', '1')                # 11 Nov camera via video decode is not needed for the dataset
    import box_hits_20261113 as bh
    box_rows, box_runs = bh.collect()
    hits_by_run = {}
    for r in box_rows:
        hits_by_run.setdefault(r['run'], []).append(r)
    runinfo = {r['lab']: r for r in box_runs}
    rows = []
    for (day, lab), path in sorted(runs_on_disk().items()):
        kind, ctrl = kind_ctrl(lab)
        hhmm = re.search(r'run_\d{8}_(\d{6})_', path).group(1)
        r = {'date': day, 'time_utc': f'{hhmm[:2]}:{hhmm[2:4]}', 'label': lab, 'kind': kind, 'controller': ctrl,
             'lateral_group': bh.group_of(lab) or '', 'belt_kmh': 1.5 if lab.startswith('fast15') else 1.0, 'zed_body_tracking': zed_state(day, hhmm),
             'camera': int(os.path.isdir(os.path.expanduser(f'~/erdem_jackal_data/ground_truth/{lab}_oakd'))), 'bag': os.path.relpath(path, os.path.expanduser('~/erdem_jackal_data'))}
        r.update(quicklook(path))
        if kind in ('protocol', 'fast'):
            r.update(protocol(path))
        if kind == 'rand':
            r.update(rand_split(path))
        if kind == 'box' and lab in runinfo and day == '2026-11-13':
            hs = hits_by_run.get(lab, [])
            ri = runinfo[lab]
            r.update(box_hits=len(hs), box_fault_run=int(ri['fault_any']), box_impact_fault_run=int(ri['impact_fault']), box_barriers=ri['n_barrier'],
                     box_hits_fault=sum(int(m['fault_d']) for m in hs), box_wcmd_pk_mean=float(np.mean([m['w_pk'] for m in hs])) if hs else np.nan,
                     box_wcmd_rms_mean=float(np.mean([m['w_rms'] for m in hs])) if hs else np.nan, box_yaw_p2p_mean=float(np.mean([m['yaw_p2p'] for m in hs])) if hs else np.nan,
                     box_pre_impact_events=';'.join(f'{t} {m}' for t, m in ri['pre_impact_events']))
        rows.append(r)
    write(os.path.join(DATA, 'runs.csv'), rows)
    keep = ['run', 'ctrl', 'k', 'th', 'normal', 'normal_lay', 'fault10', 'fault_d', 'barrier10', 'barrier_d', 'pre', 'w_pk', 'w_rms', 'v_pk', 'v_rms', 'yaw_pk', 'yaw_p2p', 'yaw_zc',
            'lid_lat_pk', 'lid_lat_p2p', 'lid_lat_zc', 'cam_lat_pk', 'cam_lat_p2p', 'cam_d', 'lid_d', 'imu_tilt', 'cam_tilt', 'cam_set_x', 'cam_set_y', 'lid_set_x', 'lid_set_y', 'win_set']
    hit_rows = [dict({'group': bh.group_of(m['run']) or ''}, **{k: (int(m[k]) if isinstance(m[k], (bool, np.bool_)) else m[k]) for k in keep}) for m in box_rows]
    write(os.path.join(DATA, 'box_hits.csv'), hit_rows)
    for src, dst in ((os.path.join(WS, 'analysis/lateral/results/lateral_ysteps.csv'), 'ysteps.csv'), (os.path.join(WS, 'analysis/lateral/results/lateral_plant_id.csv'), 'plant_id.csv'),
                     (f'{MATLAB}/design/pid_tuning_amax/results/pid_tuning_amax_table.csv', 'sim_pareto.csv'), (f'{MATLAB}/design/timing/results/lag_linear.csv', 'sim_lag.csv'),
                     (f'{MATLAB}/design/pid_tuning_amax/results/combined_table.csv', 'sim_combined.csv'),
                     (f'{MATLAB}/design/pid_tuning_amax/robustness/results/noise_check.csv', 'sim_noise_realistic.csv'),
                     (f'{MATLAB}/design/pid_tuning_amax/robustness/results/noise_check_smc_adrc.csv', 'sim_noise_realistic_smc_adrc.csv'),
                     (f'{MATLAB}/design/timing/results/lag_linear_smc_adrc.csv', 'sim_lag_smc_adrc.csv')):
        if os.path.isfile(src):
            shutil.copy(src, os.path.join(DATA, dst))
    write(os.path.join(DATA, 'sim_sweeps_ms1455.csv'), design_sweeps())
    gz = []
    for base, dly in (('protocol_gz_delay0', 0), ('protocol_gz_delay', 100)):
        for d in sorted(glob.glob(os.path.expanduser(f'~/erdem_jackal_data/{base}/*_gz_*'))):
            mf = os.path.join(d, 'metrics.txt')
            if not os.path.isfile(mf):
                continue
            t = open(mf).read()
            g = lambda name: (float(re.search(re.escape(name) + r'\s+([-+\d.]+)', t).group(1)) if re.search(re.escape(name) + r'\s+([-+\d.]+)', t) else np.nan)
            ctrl = re.search(r'_gz_([a-z]+)', os.path.basename(d)).group(1)
            gz.append({'run': os.path.basename(d), 'controller': ctrl, 'delay_ms': dly, 'bs_x_peak_mm': g('Belt start: x peak [mm]'), 'x_overshoot_pct': g('x step +50 mm: overshoot [%]'),
                       'ss_x_rms_mm': g('Steady x RMS [mm]'), 'stop_x_peak_mm': g('Console STOP: x peak [mm]')})
    write(os.path.join(DATA, 'gz_delay.csv'), gz)
    print(f'runs.csv {len(rows)} runs, box_hits.csv {len(hit_rows)} hits -> {DATA}')


def design_sweeps():
    """Design sweeps at Ms 1.455, a_max 1.9, design noise model, worst lag case (pid_tuning_amax cell files; tune_smc_adrc): one row per feasible design.
    PI: ray r; PID: rays (r, Td); SMC: lambda_x (shape); ADRC: wo/wc (shape; grid48 + grid100 merged). chosen = 1 for the design used on the robot."""
    import scipy.io as sio
    res = f'{MATLAB}/design/pid_tuning_amax/results'
    ld = lambda f, k: sio.loadmat(os.path.join(res, f), squeeze_me=True, struct_as_record=False)[k]
    out = []
    for c in ('PI', 'PID'):
        cell = ld(f'cell_a190_ms1455_{c}.mat', 'cell')
        for x in cell.X:
            if np.isfinite(x.peak):
                out.append({'controller': c.lower(), 'param': 'r' if c == 'PI' else 'r;Td', 'value': f'{x.r:.4g}' if c == 'PI' else f'{x.r:.4g};{x.Td:.4g}', 'peak_mm': round(float(x.peak), 3),
                            'cmd_v_std_mms': round(float(x.std), 4), 'Ms': round(float(x.ms), 4), 'chosen': int(abs(x.r - cell.best.r) < 1e-9 and abs(x.Td - cell.best.Td) < 1e-9)})
    for c, files, chosen in (('smc', ('SMC_ms1455_a190.mat',), 1.8166), ('adrc', ('ADRC_ms1455_a190_grid48.mat', 'ADRC_ms1455_a190_grid100.mat'), 48)):
        seen = {}
        for f in files:
            for x in ld(f'smc_adrc/{f}', 'T').X:
                if np.isfinite(x.peak) and round(float(x.shape), 3) not in seen:
                    seen[round(float(x.shape), 3)] = x
        for k in sorted(seen):
            x = seen[k]
            out.append({'controller': c, 'param': 'lambda_x' if c == 'smc' else 'wo/wc', 'value': f'{x.shape:.4g}', 'peak_mm': round(float(x.peak), 3), 'cmd_v_std_mms': round(float(x.std), 4),
                        'Ms': round(float(x.ms), 4), 'chosen': int(abs(x.shape - chosen) < 1e-3)})
    return out


if __name__ == '__main__':
    main()
