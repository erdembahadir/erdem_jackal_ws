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
    write(os.path.join(DATA, 'steady_lateral.csv'), steady_lateral(box_runs, rows))
    write(os.path.join(DATA, 'cam_lidar.csv'), cam_lidar(rows))
    write(os.path.join(DATA, 'smc_layer.csv'), smc_layer(rows))
    fits, traces = sysid_fits()
    write(os.path.join(DATA, 'sysid_fits.csv'), fits)
    write(os.path.join(DATA, 'sysid_traces.csv'), traces)
    write(os.path.join(DATA, 'lateral_trace.csv'), lateral_trace())
    shutil.copy(f'{MATLAB}/sysid/sysid_fit_results_20261026.csv', os.path.join(DATA, 'sysid_matlab_20261026.csv'))
    shutil.copy(os.path.expanduser('~/erdem_jackal_data/timing_fix/timing_before.json'), os.path.join(DATA, 'timing_floor_20261111.json'))
    print(f'runs.csv {len(rows)} runs, box_hits.csv {len(hit_rows)} hits -> {DATA}')


STEADY_START, STEADY_END_GAP = 12.0, 2.0     # the pre-impact steady window of box_hits_20261113.collect(): belt start + 12 s .. first disturbance - 2 s


def steady_lateral(box_runs, rows):
    """Lateral position (lidar pose, y error) in one steady window per run: belt start + 12 s .. 2 s before the first disturbance.
    Box runs: the window of box_hits_20261113.collect() (belt start from the treadmill state, first disturbance = the first laying event).
    Protocol / fast runs: belt start = the first estimate with belt speed >= VB_DETECT (protocol_metrics), first disturbance = the first set-point step."""
    from erdem_treadmill_tools import protocol_metrics as pm
    out = []
    for r in box_runs:
        st = r['steady']
        if not st or r['lab'] == 'box25_pid_r1':
            continue
        out.append({'label': r['lab'], 'kind': 'box', 'controller': r['ctrl'], 'win_start_s': st['win'][0] - r['belt'][0], 'win_end_s': st['win'][1] - r['belt'][0],
                    'win_len_s': st['win'][1] - st['win'][0], 'y_mean_mm': st['y_mean'], 'y_std_mm': st['y_rms'], 'y_maxabs_mm': st['y_max']})
    for r in rows:
        if r['kind'] not in ('protocol', 'fast'):
            continue
        D, _ = pm.read_bag(os.path.expanduser(f"~/erdem_jackal_data/{r['bag']}"), 1.9)
        sp_t, est_t, vb = np.asarray(D['sp_t']), np.asarray(D['est_t']), np.asarray(D['vb_hat'])
        t0 = float(est_t[np.nonzero((est_t >= sp_t[0]) & (vb >= pm.VB_DETECT))[0][0]])
        t, y = np.asarray(D['pose_t']), 1e3 * (np.asarray(D['pose'])[:, 1] - float(D['sp'][0][1]))
        k = (t >= t0 + STEADY_START) & (t <= sp_t[1] - STEADY_END_GAP)
        out.append({'label': r['label'], 'kind': r['kind'], 'controller': r['controller'], 'win_start_s': STEADY_START, 'win_end_s': float(sp_t[1] - STEADY_END_GAP - t0),
                    'win_len_s': float(t[k][-1] - t[k][0]), 'y_mean_mm': float(np.mean(y[k])), 'y_std_mm': float(np.std(y[k])), 'y_maxabs_mm': float(np.max(np.abs(y[k])))})
    return out


def smc_layer(rows):
    """SMC runs: the largest |s_x| (control_debug.d_x of the SMC plugin, the longitudinal sliding variable) while the SMC was active, to compare with the boundary layer phi_x."""
    import quicklook as ql
    out = []
    for r in rows:
        if r['controller'] != 'smc':
            continue
        d, cnt, t0, dur = ql.read(os.path.expanduser(f"~/erdem_jackal_data/{r['bag']}"))
        m = [x for _, x in d['/treadmill/control_debug'] if x.controller == 'smc']
        sx = np.abs([x.d_x for x in m])
        out.append({'label': r['label'], 'kind': r['kind'], 'n': len(sx), 'sx_abs_max_m': float(sx.max()), 'sx_abs_p99_m': float(np.percentile(sx, 99))})
    return out


CAM_OFFSET_13NOV = -0.002    # robot - PC clock offset [s] on 13 Nov (lab_notes_20261113.md: -1.6 / -2.4 ms; box_20261113.md uses -0.002)
BS_WIN = 10.0                # belt-start window [s] for the camera / lidar comparison


def cam_lidar(rows):
    """Camera (OAK-D robot tag, treadmill frame, along-belt axis from the camera's own motion) against the lidar pose and the EKF estimate at the belt start, for every run
    with a treadmill-frame camera file (13 Nov). Signed peak of x from the pre-start position (median of belt start - 4 .. - 0.5 s) in belt start .. + BS_WIN s,
    and the RMS of camera - lidar over that window (camera interpolated onto the lidar times)."""
    import box_20261113 as bx
    out = []
    for r in rows:
        if not os.path.isfile(os.path.expanduser(f"~/erdem_jackal_data/ground_truth/{r['label']}_oakd/tag_pose_treadmill.csv")):
            continue
        R = bx.load(r['label'], CAM_OFFSET_13NOV)
        u, v, ru, rv = bx.axes_from_motion(R)
        b0 = R['belt'][0]
        res = {'label': r['label'], 'kind': r['kind'], 'controller': r['controller'], 'r_along': ru, 'r_lateral': rv, 'cam_found': R['cam_found']}
        series = {'cam': (R['cam_t'], R['cam'][:, :2] @ u), 'lid': (R['lid_t'], R['lid'][:, 0]), 'est': (R['est_t'], R['est'][:, 0])}
        rel = {}
        for nm, (t, x) in series.items():
            pre = (t >= b0 - 4) & (t <= b0 - 0.5)
            k = (t >= b0) & (t <= b0 + BS_WIN)
            xr = x - np.median(x[pre])
            rel[nm] = (t[k], xr[k])
            res[f'{nm}_bs_peak_mm'] = float(xr[k][np.argmax(np.abs(xr[k]))])
        tl, xl = rel['lid']
        res['cam_minus_lid_rms_mm'] = float(np.sqrt(np.mean((np.interp(tl, *rel['cam']) - xl) ** 2)))
        out.append(res)
    return out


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


SYSID_BAGS = (('2026-10-26', 'bags/sysid_linear_steps_20261026_161009'), ('2026-10-26', 'bags/sysid_linear_steps_20261026_161645'),
              ('2026-11-11', 'bags/sysid_linear_steps_20261111_121022'))
SYSID_DT = 0.005             # fit grid [s] of analysis/actuator_battery/battery_lag.fit (FOPDT: T 0-0.25 s, tau 0.01-0.40 s, 5 ms steps)
TRACE_DT = 0.02              # decimation of the stored traces [s]


def sysid_fits():
    """Linear-channel actuator FOPDT (v_cmd -> mean wheel speed, K e^(-Ts) / (tau s + 1)) refitted with the same Python fit for the 26 Oct sysid step bags and
    the 11 Nov floor step bag (platform/cmd_vel -> joint_states x wheel radius, floor_step_check.read). Returns the fit table and the traces (command, wheel
    speed, model) on a TRACE_DT grid for the appendix figure."""
    sys.path.insert(0, os.path.join(WS, 'analysis', 'actuator_battery'))
    import battery_lag as bl
    import floor_step_check as fs
    fits, traces = [], []
    for day, rel in SYSID_BAGS:
        d = fs.read(os.path.expanduser(f'~/erdem_jackal_data/{rel}'))
        c, j = d[f'{fs.NS}/platform/cmd_vel'], d[f'{fs.NS}/platform/joint_states']
        t00 = c[0, 0]
        tc, uc, tw, yw = c[:, 0] - t00, c[:, 1], j[:, 0] - t00, j[:, 1]
        K, tau, T, fit = bl.fit(tc, uc, tw, yw, dt=SYSID_DT)
        rec = os.path.basename(rel)
        fits.append({'recording': rec, 'date': day, 'K': K, 'tau_s': tau, 'T_s': T, 'fit_pct': fit, 'n_cmd': len(c), 'duration_s': float(tc[-1])})
        g = np.arange(max(tc[0], tw[0]) + 0.3, min(tc[-1], tw[-1]), SYSID_DT)
        u = uc[np.clip(np.searchsorted(tc, g, side='right') - 1, 0, len(uc) - 1)]
        n = int(round(T / SYSID_DT)); ud = np.concatenate([np.full(n, u[0]), u[:len(u) - n]])
        a = SYSID_DT / (tau + SYSID_DT); x = np.empty_like(ud); acc = ud[0]
        for i, v in enumerate(ud):
            acc += a * (v - acc); x[i] = acc
        y = np.interp(g, tw, yw)
        k = max(1, int(round(TRACE_DT / SYSID_DT)))
        for i in range(0, len(g), k):
            traces.append({'recording': rec, 't_s': g[i], 'v_cmd': u[i], 'v_wheel': y[i], 'v_model': K * x[i]})
    return fits, traces


LAT_TRACE_RUN = 'proto_pid_10_r3'   # tuned PID, 1.0 km/h protocol run (lateral plant fit in plant_id.csv)


def lateral_trace():
    """w_cmd, gyro z and the identified lateral plant k * deadband(lag(w_cmd(t - T), tau)) + b for one run, with the parameters of plant_id.csv (fit of
    analysis/lateral/lateral_validation.plant_id over the belt run). Sampled at the fit grid (10 ms) and decimated to TRACE_DT."""
    sys.path.insert(0, os.path.join(WS, 'analysis', 'lateral'))
    import lat_common as L
    import lateral_validation as lv
    p = next(r for r in csv.DictReader(open(os.path.join(DATA, 'plant_id.csv'))) if r['label'] == LAT_TRACE_RUN)
    k, T, tau, dlt, b = (float(p[c]) for c in ('k', 'T', 'tau', 'deadband', 'bias'))
    R = L.load(LAT_TRACE_RUN); dt = 0.01
    b0, b1 = R['belt']
    g = np.arange(b0 + 5, b1 - 3, dt)
    w = lv.resample(R['cmd'][:, 0], R['cmd'][:, 2], g)
    gz = lv.resample(R['gyro'][:, 0], R['gyro'][:, 1], g)
    n = int(round(T / dt)); wd = np.r_[np.full(n, w[0]), w[:len(w) - n]] if n else w
    m = k * lv.deadband(lv.lag1(wd, tau, dt), dlt) + b
    s = max(1, int(round(TRACE_DT / dt)))
    return [{'label': LAT_TRACE_RUN, 't_s': g[i] - b0, 'w_cmd': w[i], 'gyro_z': gz[i], 'model': m[i]} for i in range(0, len(g), s)]


if __name__ == '__main__':
    main()
