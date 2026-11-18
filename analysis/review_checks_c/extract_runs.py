#!/usr/bin/env python3
"""Round c: one pass over every hardware bag of the three robot copies (11, 13, 18 Nov 2026) -> extract_runs.csv (per bag) and extract_impacts.csv (per impact).
Per bag: duration, controller, belt run (FTMS state), console speed, EKF belt speed, camera folder, supervisor events, lidar_pose latency_ms / processing_ms / age (receive - stamp),
steady-window mean y / yaw, lateral-law regression (wn, zeta from p_yaw vs eyaw, ey; ADRC wc from the same), i_y; for box runs the impacts (gyro spike clusters > 80 mrad/s after belt start + 8 s).
Needs ROS 2 (source ~/erdem_env.sh); run from this folder; takes ~10-20 min."""
import csv, glob, os, re, sys
import numpy as np
sys.path.insert(0, '../robot_bringup'); sys.path.insert(0, '../lateral')
import quicklook as q
DATA = os.path.expanduser('~/erdem_jackal_data')
DAYS = {'robot_copy_20261111': '2026-11-11', 'robot_copy_20261113': '2026-11-13', 'robot_copy_20261118': '2026-11-18'}
NS = '/j100_0948'

def bags():
    out = []
    for d, day in DAYS.items():
        for g in sorted(glob.glob(f'{DATA}/{d}/bags/run_*')):
            if os.path.isdir(g) and os.path.isfile(os.path.join(g, 'metadata.yaml')):
                m = re.match(r'run_(\d{8})_(\d{6})_(.*)', os.path.basename(g)); out.append((day, m.group(2), m.group(3), g))
    return out

def ts(msg): return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

def one(day, hhmm, lab, path):
    d, cnt, t0, dur = q.read(path); r = dict(date=day, time_utc=f'{hhmm[:2]}:{hhmm[2:4]}:{hhmm[4:]}', label=lab, bag=os.path.relpath(path, DATA), dur_s=round(dur, 1)); det = {}
    r['camera'] = int(os.path.isdir(f'{DATA}/ground_truth/{lab}_oakd'))
    st = [(t - t0, m.speed) for t, m in d.get('/treadmill/state', [])]
    on = [t for t, v in st if v > 0.05]
    es = np.array([(t - t0, m.x, m.y, m.yaw, m.belt_speed) for t, m in d.get('/treadmill/estimate', [])]) if '/treadmill/estimate' in d else np.zeros((0, 5))
    if on: b0, b1 = on[0], on[-1]; sp = np.array([v for t, v in st if v > 0.05]); r['console_kmh_median'] = round(3.6 * np.median(sp), 3); r['console_kmh_max'] = round(3.6 * sp.max(), 3)
    elif len(es): vb = es[:, 4]; sm = np.convolve(vb, np.ones(25) / 25, 'same'); idx = np.where(sm > 0.1)[0]; b0, b1 = (es[idx[0], 0], es[idx[-1], 0]) if len(idx) else (np.nan, np.nan)
    else: b0 = b1 = np.nan
    r['belt_on_s'] = round(b0, 1) if np.isfinite(b0) else ''; r['belt_off_s'] = round(b1, 1) if np.isfinite(b1) else ''; r['belt_duration_s'] = round(b1 - b0, 1) if np.isfinite(b0) else ''
    r['n_ftms_state'] = len(st)
    db = d.get('/treadmill/control_debug', [])
    if db:
        td = np.array([t - t0 for t, _ in db]); mode = np.array([m.mode for _, m in db]); ctrl = np.array([m.controller for _, m in db]); g = lambda a: np.array([getattr(m, a) for _, m in db])
        eng = mode != 'disengaged'; r['engaged_s'] = round(float(eng.sum() * np.median(np.diff(td))), 1)
        if eng.any(): cs, cn = np.unique(ctrl[eng], return_counts=True); r['controller'] = str(cs[np.argmax(cn)])
        run = mode == 'run'; r['run_mode_s'] = round(float(run.sum() * np.median(np.diff(td))), 1)
        r['sat_w_pct'] = round(100 * float(g('sat_w')[eng].mean()), 3) if eng.any() else ''
        if np.isfinite(b0):
            kk = run & (td >= b0 + 20) & (td <= b1 - 3)
            if kk.sum() > 100:
                vb = np.median(g('v_b_hat')[kk]); ey, eyaw, pyaw, iy = g('ey')[kk], g('eyaw')[kk], g('p_yaw')[kk], g('i_y')[kk]
                r['i_y_mean'] = round(float(iy.mean()), 5); r['i_y_absmax'] = round(float(np.abs(iy).max()), 5); r['vb_hat_med'] = round(float(vb), 4)
                # lateral law regression: PID p_yaw = -(2 zeta wn) eyaw - (wn^2/vb) ey  (+ ADRC: w*b0 = -wc^2 ey - 2 wc yd - z2, yd ~ vb sin(yaw)) -> report PID-form wn, zeta
                if r.get('controller') == 'pid':      # logged p_yaw = -2 zeta wn eyaw and p_y = -(wn^2 / vs) ey: slopes through the origin
                    ff = abs(np.median(g('ff')[kk])); py = g('p_y')[kk]; kpsi = -(eyaw @ pyaw) / (eyaw @ eyaw); ky = -(ey @ py) / (ey @ ey); wn = np.sqrt(ky * ff)
                    r['law_kpsi_fit'] = round(float(kpsi), 4); r['law_ky_fit'] = round(float(ky), 4); r['law_wn_fit'] = round(float(wn), 4); r['law_zeta_fit'] = round(float(kpsi / (2 * wn)), 3); r['law_ff_mps'] = round(float(ff), 4)
                elif r.get('controller') == 'adrc':
                    w = g('w_cmd')[kk]; yd = vb * np.sin(eyaw); z2 = iy; X = np.column_stack([ey, yd]); coef, *_ = np.linalg.lstsq(X, w * vb + z2, rcond=None)
                    if coef[0] < 0 and coef[1] < 0: r['law_wc_fit'] = round(float(-coef[1] / 2), 3); r['law_wc_from_ey'] = round(float(np.sqrt(-coef[0])), 3)
    # estimate, steady window (pre-event): belt on + 20 s .. min(belt off - 3, first protocol event / impact - 2)
    pe = [t - t0 for t, _ in d.get('/treadmill/protocol_event', [])]
    gy = np.array([(ts(m) - t0, m.angular_velocity.z) for _, m in d.get('/j100_0948/sensors/imu_0/data', d.get('/j100_0948/sensors/imu_0/data'.replace('/j100_0948', NS), []))]) if (NS + '/sensors/imu_0/data') in d else np.zeros((0, 2))
    imp = []
    if lab.startswith('box') and np.isfinite(b0) and len(gy):
        k = (np.abs(gy[:, 1]) > 0.08) & (gy[:, 0] > b0 + 8)
        for t in gy[k, 0]:
            if not imp or t - imp[-1] > 4.0: imp.append(float(t))
    r['n_impacts'] = len(imp)
    if len(es) and np.isfinite(b0):
        ev = [t for t in pe if t > b0 + 20] + imp; end = min([b1 - 3] + [t - 2 for t in ev[:1]] if ev else [b1 - 3])
        k = (es[:, 0] >= b0 + 20) & (es[:, 0] <= end)
        if k.sum() > 200:
            r['pre_window_s'] = round(end - (b0 + 20), 1); r['y_mean_mm'] = round(1e3 * es[k, 2].mean(), 2); r['y_sd_mm'] = round(1e3 * es[k, 2].std(), 2); r['yaw_mean_deg'] = round(float(np.degrees(es[k, 3].mean())), 3)
            r['vb_est_mps'] = round(float(es[k, 4].mean()), 4)
    # lidar pose timing
    lp = d.get('/treadmill/lidar_pose', [])
    if lp:
        rx = np.array([t for t, _ in lp]); stamp = np.array([ts(m) for _, m in lp]); age = 1e3 * (rx - stamp); lat = np.array([m.latency_ms for _, m in lp]); pr = np.array([m.processing_ms for _, m in lp]); val = np.array([m.valid for _, m in lp])
        r.update(n_lidar_pose=len(lp), n_lidar_invalid=int((~val).sum()), age_med_ms=round(float(np.median(age)), 1), age_p95_ms=round(float(np.percentile(age, 95)), 1), lat_med_ms=round(float(np.median(lat)), 1),
                 lat_p95_ms=round(float(np.percentile(lat, 95)), 1), proc_med_ms=round(float(np.median(pr)), 1), proc_p95_ms=round(float(np.percentile(pr, 95)), 1),
                 age_minus_lat_med_ms=round(float(np.median(age - lat)), 1), stamp_interval_ms=round(1e3 * float(np.median(np.diff(stamp))), 1), stamp_interval_sd_ms=round(1e3 * float(np.std(np.diff(stamp))), 2))
        det['lp'] = dict(t=rx - t0, age=age, lat=lat, proc=pr)
    for nm, key in (('imu_age_med_ms', NS + '/sensors/imu_0/data'), ('joint_age_med_ms', NS + '/platform/joint_states')):
        if key in d: m = d[key]; r[nm] = round(1e3 * float(np.median([t - ts(x) for t, x in m])), 1)
    sev = [(round(t - t0, 1), m.data) for t, m in d.get('/treadmill/supervisor_event', [])]
    r['sup_events'] = len(sev); r['sup_event_list'] = ';'.join(f'{a}:{b}' for a, b in sev); r['fault_any'] = int(any('fault' in b or 'estop' in b for a, b in sev))
    # impacts
    cm = np.array([(t - t0, m.w_cmd) for t, m in db]) if db else np.zeros((0, 2))
    ims = []
    for n, t in enumerate(imp):
        b = (es[:, 0] >= t - 6) & (es[:, 0] <= t - 1.5); yb = 1e3 * np.median(es[b, 2]); yawb = float(np.degrees(np.median(es[b, 3])))
        a = (es[:, 0] >= t - 0.5) & (es[:, 0] <= t + 4.0); e1 = (es[:, 0] >= t) & (es[:, 0] <= t + 1.5); e2 = (es[:, 0] >= t + 0.5) & (es[:, 0] <= t + 4.0)
        wk = (cm[:, 0] >= t) & (cm[:, 0] <= t + 3.0)
        kl = (np.array([t_ - t0 for t_, _ in lp]) >= t - 1) & (np.array([t_ - t0 for t_, _ in lp]) <= t + 3) if lp else np.zeros(0, bool)
        pw = [(a_, b_) for a_, b_ in sev if t - 1 <= a_ <= t + 12]
        ims.append(dict(n=n + 1, t=t, y_pre_mm=yb, yaw_pre_deg=yawb, y_min_mm=1e3 * es[e1, 2].min(), y_max_mm=1e3 * es[e2, 2].max(), yaw_p2p_deg=float(np.degrees(es[a, 3].max() - es[a, 3].min())),
                        w_cmd_pk=float(np.abs(cm[wk, 1]).max()) if wk.any() else np.nan, lat_imp_ms=float(np.median(det['lp']['lat'][kl])) if kl.any() else np.nan, events=';'.join(f'{a_}:{b_}' for a_, b_ in pw)))
    det['impacts'] = ims
    return r, det

if __name__ == '__main__':
    rows, dets = [], {}
    only = sys.argv[1:]
    for day, hhmm, lab, path in bags():
        if only and not any(o in path for o in only): continue
        try: r, det = one(day, hhmm, lab, path)
        except Exception as e: print('FAIL', path, repr(e)); continue
        rows.append(r); dets[r['bag']] = det; print(day, hhmm, lab, r.get('controller'), r.get('n_impacts'), r.get('lat_p95_ms'), flush=True)
    keys = []
    for r in rows:
        for k in r:
            if k not in keys: keys.append(k)
    out = 'extract_runs.csv' if not only else 'extract_runs_partial.csv'
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    imp = [dict(bag=b, **im) for b, d in dets.items() for im in d['impacts']]
    if imp:
        with open(out.replace('extract_runs', 'extract_impacts'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(imp[0])); w.writeheader(); [w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}) for r in imp]
