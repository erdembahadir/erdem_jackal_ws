#!/usr/bin/env python3
"""Box runs re-analysed from the FRONT-WHEEL HIT (not from the IMU "laying" events). Writes analysis/disturbance/results/box_20261113.md.

Definitions
- laying event: a cluster of the high-passed IMU z acceleration (drops.imu_events) = the box being laid / placed by hand (13 Nov video): NOT an impact.
- hit: the first sample >= a laying event where the 1 s high-passed IMU z acceleration |hp| > 3 m/s^2 within 8 s; events that lead to the same hit (< 0.5 s apart) are one hit;
  events with no such sample (e.g. the belt stop) are no hit. Only hits inside the belt run (belt start + 8 s .. belt end - 4 s).
- baseline for all deviations: the median 5-1 s before the earliest laying event that belongs to the hit (after the previous hit + 3 s), else 6-1 s before the hit.
- NORMAL-MODE hit: supervisor `normal` for the 2 s before the hit and no fault (estop / fault_*; a lidar-outage hold is not a fault, flag H) earlier in the run. Fault in 10 s: a fault event in [hit, hit + 10 s];
  barrier in 10 s: a barrier event in [hit, hit + 10 s]; pre-hit event: a barrier / fault event between the previous hit (or belt start) and the hit.
- times (settling to 5 mm, oscillation window, commands, tilt) all from the hit.
"""
import argparse
import glob
import os
import sys
from math import comb

import numpy as np
from scipy.stats import mannwhitneyu

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'docs', 'ground_truth'))
import box_20261113 as bx  # noqa: E402
import drops  # noqa: E402

HIT_G, HIT_SEARCH = 3.0, 8.0
W_OSC, W_CMD, W_TILT, W_SET = 10.0, 5.0, 5.0, 15.0
DB_Y, DB_YAW = 3.0, 0.15
FAULT_STATES = ('estop', 'fault_track', 'fault_walk', 'fault_stopped')     # safety faults; a lidar-outage `hold` is not counted (flag H)


def hp_az(t, az):
    return az - np.convolve(np.pad(az, (33, 32), mode='edge'), np.ones(66) / 66, 'valid')


def find_hits(R):
    t, az = R['imu_t'], R['az']
    h = hp_az(t, az)
    b0, b1 = R['belt']
    ev = [e for e in (x[0] for x in drops.imu_events(t, az)) if b0 + 8 <= e <= b1 - 3]
    cand = []
    for e in ev:
        k = np.where((t >= e) & (t <= e + HIT_SEARCH) & (np.abs(h) > HIT_G))[0]
        if len(k):
            cand.append((float(t[k[0]]), e))
    cand.sort()
    hits = []
    for th, e in cand:
        if hits and th - hits[-1]['hit'] < 0.5:
            hits[-1]['events'].append(e)
            continue
        hits.append({'hit': th, 'events': [e]})
    hits = [x for x in hits if b0 + 8 <= x["hit"] <= b1 - 4]
    prev = None
    for x in hits:
        lay = [e for e in ev if e < x['hit'] and (prev is None or e > prev + 3.0) and e >= x['hit'] - 15.0]
        x['lay'] = lay
        x['base'] = (min(lay) - 5.0, min(lay) - 1.0) if lay and min(lay) < x['hit'] - 1.0 else (x['hit'] - 6.0, x['hit'] - 1.0)
        prev = x['hit']
    # events that were not hits (laying events and others), for the report
    return hits, ev


def smooth(t, x, s=0.5):
    n = max(1, int(round(s / np.median(np.diff(t)))))
    return drops._movmed(x, n)


def dev(t, x, base):
    xs = smooth(t, x)
    k = (t >= base[0]) & (t <= base[1])
    return xs - np.nanmedian(xs[k])


def crossings(x, db):
    state, n = 0, 0
    for v in x:
        if v > db and state <= 0:
            n += 1 if state == -1 else 0; state = 1
        elif v < -db and state >= 0:
            n += 1 if state == 1 else 0; state = -1
    return n


def settle(t, d, th, end, tol=5.0):
    w = (t >= th) & (t <= end)
    if w.sum() < 3:
        return np.nan
    ex = np.abs(d[w]) >= tol
    if not ex.any():
        return 0.0
    if ex[-1]:
        return np.nan
    return float(t[w][np.where(ex)[0][-1] + 1] - th)


def hit_metrics(R, hit, nxt, u, v):
    th, base = hit['hit'], hit['base']
    M = {'th': th, 'base': base}
    end_set = th + W_SET if nxt is None else min(th + W_SET, nxt - 0.5)
    M['win_set'] = end_set - th
    M['nocam'] = R['cam_src'].startswith('none')
    M['trunc'] = nxt is not None and nxt - 0.5 < th + W_OSC
    tc, C = R['cam_t'], R['cam']
    if R['cam_src'].startswith('none'):
        for k_ in ('cam_along_pk', 'cam_lat_pk', 'cam_d', 'cam_lat_p2p', 'cam_lat_zc', 'cam_set_x', 'cam_set_y', 'cam_set_xy'):
            M[k_] = np.nan
    else:
        al, la = C[:, :2] @ u, C[:, :2] @ v
        dal, dla = dev(tc, al, base), dev(tc, la, base)
        wo = (tc >= th) & (tc <= th + W_OSC); wp = (tc >= th + 0.3) & (tc <= th + W_OSC)
        M['cam_along_pk'] = float(dal[wo][np.abs(dal[wo]).argmax()]); M['cam_lat_pk'] = float(dla[wo][np.abs(dla[wo]).argmax()])
        M['cam_d'] = float(np.hypot(dal[wo], dla[wo]).max())
        M['cam_lat_p2p'] = float(np.ptp(dla[wp])); M['cam_lat_zc'] = crossings(dla[wp], DB_Y)
        M['cam_set_x'] = settle(tc, dal, th, end_set); M['cam_set_y'] = settle(tc, dla, th, end_set)
        M['cam_set_xy'] = settle(tc, np.hypot(dal, dla), th, end_set)
    tl, L = R['lid_t'], R['lid']
    dlx, dly, dlw = dev(tl, L[:, 0], base), dev(tl, L[:, 1], base), dev(tl, L[:, 2], base)
    wlo = (tl >= th) & (tl <= th + W_OSC); wlp = (tl >= th + 0.3) & (tl <= th + W_OSC)
    M['lid_d'] = float(np.hypot(dlx[wlo], dly[wlo]).max()); M['lid_lat_pk'] = float(dly[wlo][np.abs(dly[wlo]).argmax()])
    M['lid_lat_p2p'] = float(np.ptp(dly[wlp])); M['lid_lat_zc'] = crossings(dly[wlp], DB_Y)
    M['lid_set_x'] = settle(tl, dlx, th, end_set); M['lid_set_y'] = settle(tl, dly, th, end_set)
    M['yaw_pk'] = float(dlw[wlo][np.abs(dlw[wlo]).argmax()]); M['yaw_p2p'] = float(np.ptp(dlw[wlp])); M['yaw_zc'] = crossings(dlw[wlp], DB_YAW)
    wt = (tc >= th - 0.5) & (tc <= th + W_TILT)
    if np.isfinite(R['cam_rp']).all():
        Dr = np.column_stack([dev(tc, R['cam_rp'][:, 0], base), dev(tc, R['cam_rp'][:, 1], base)])
        M['cam_tilt'] = float(np.hypot(Dr[wt, 0], Dr[wt, 1]).max())
    else:
        M['cam_tilt'] = np.nan
    ti = R['imu_t']; wi = (ti >= th - 0.5) & (ti <= th + W_TILT)
    Di = np.column_stack([dev(ti, R['imu_rp'][:, 0], base), dev(ti, R['imu_rp'][:, 1], base)])
    M['imu_tilt'] = float(np.hypot(Di[wi, 0], Di[wi, 1]).max())
    tcm = R['cmd_t']; wc = (tcm >= th) & (tcm <= th + W_CMD)
    kb = (tcm >= base[0]) & (tcm <= base[1])
    for k, nm in ((0, 'v'), (1, 'w')):
        dd = R['cmd'][:, k] - np.median(R['cmd'][kb, k])
        M[f'{nm}_pk'] = float(np.abs(dd[wc]).max()); M[f'{nm}_rms'] = float(np.sqrt(np.mean(dd[wc] ** 2)))
    return M


def fmtp(x):
    return '< 0.001' if x < 0.001 else f'= {x:.3f}'


def fisher_two_sided(a_yes, a_n, b_yes, b_n):
    tot = a_yes + b_yes; N = a_n + b_n
    pr = lambda k: comb(a_n, k) * comb(b_n, tot - k) / comb(N, tot)
    p0 = pr(a_yes)
    return sum(pr(k) for k in range(max(0, tot - b_n), min(a_n, tot) + 1) if pr(k) <= p0 + 1e-12)


def discover():
    labs = []
    for dd in bx.BAGDIRS:
        for g in sorted(glob.glob(f'{dd}/run_*_box*')):
            if os.path.isdir(g):
                lab = '_'.join(os.path.basename(g).split('_')[3:])
                if lab not in labs and os.path.isfile(os.path.join(g, 'metadata.yaml')) and lab != 'box_pid_r1':
                    labs.append(lab)     # camera optional (13 Nov runs after the main block have no OAK-D recording)
    return labs


def qinfo(lab):
    """From the robot's quick-look file of the run: belt-start x peak, battery start, localizer latency p95, lidar_pose age median / p95 and its flag."""
    import re
    f = [g for dd in bx.BAGDIRS for g in sorted(glob.glob(f'{dd}/run_*_{lab}.quicklook.txt'))]
    if not f:
        return {}
    t = open(f[-1]).read()
    out = {}
    m = re.search(r'belt-start x peak ([+-][\d.]+) mm', t); out['bs'] = float(m.group(1)) if m else np.nan
    m = re.search(r'battery: start ([\d.]+) V', t); out['bat'] = float(m.group(1)) if m else np.nan
    m = re.search(r'localizer latency_ms p95 all ([\d.]+)', t); out['lat'] = float(m.group(1)) if m else np.nan
    m = re.search(r'/treadmill/lidar_pose\s+([\d.]+)\s+([\d.]+)\s+[\d.]+\s+[\d.]+(.*)', t)
    out['age'] = (float(m.group(1)), float(m.group(2)), 'CHECK' if 'OUTSIDE' in m.group(3) else 'ok') if m else None
    m = re.search(r'/(\d{6})_', f[-1]); out['hhmm'] = re.search(r'run_\d{8}_(\d{6})_', f[-1]).group(1)
    return out


def bt_state(hhmm):
    """ZED body tracking: runtime-off at 16:54 UTC; the robot rebooted at 18:26 and 19:01 UTC (21:26 / 22:01 local) and body tracking was ON after both (not switched off again)."""
    return 'off (runtime, 16:54)' if hhmm < '182600' else 'ON (after the 18:26 / 19:01 reboots)'


def group_of(lab):
    if not lab.startswith('box25_') or not lab.endswith(('_r2', '_r3', '_r4', '_r1')) or lab == 'box25_pid_r1':
        return None
    return 'slow' if lab.split('_')[1] in ('adrc', 'pidslow') else 'fast'


def ctrl_of(lab):
    return lab.split('_')[1]


METRICS = [('cam_d', 'horizontal displacement peak d, camera [mm]', '{:.0f}', False), ('lid_d', 'horizontal displacement peak d, lidar [mm]', '{:.0f}', False), ('cam_lat_pk', 'lateral peak, camera [mm]', '{:+.0f}', True), ('lid_lat_pk', 'lateral peak, lidar [mm]', '{:+.0f}', True), ('lid_lat_p2p', 'lateral peak-to-peak 0.3-10 s, lidar [mm]', '{:.0f}', False), ('cam_lat_p2p', 'lateral peak-to-peak 0.3-10 s, camera [mm]', '{:.0f}', False),
           ('cam_lat_zc', 'y zero-crossings in 10 s, camera', '{:.0f}', False), ('lid_lat_zc', 'y zero-crossings in 10 s, lidar', '{:.0f}', False),
           ('yaw_pk', 'yaw peak, lidar [deg]', '{:+.2f}', True), ('yaw_p2p', 'yaw peak-to-peak 0.3-10 s, lidar [deg]', '{:.2f}', False),
           ('yaw_zc', 'yaw zero-crossings in 10 s, lidar', '{:.0f}', False), ('cam_tilt', 'tilt peak, camera [deg]', '{:.1f}', False),
           ('imu_tilt', 'tilt peak, IMU orientation [deg]', '{:.1f}', False), ('v_pk', 'v_cmd peak deviation 5 s [m/s]', '{:.3f}', False),
           ('v_rms', 'v_cmd RMS deviation 5 s [m/s]', '{:.3f}', False), ('w_pk', 'w_cmd peak 5 s [rad/s]', '{:.3f}', False),
           ('w_rms', 'w_cmd RMS 5 s [rad/s]', '{:.3f}', False),
           ('cam_set_x', 'settling to 5 mm, x (along belt), camera [s]', '{:.1f}', False), ('cam_set_y', 'settling to 5 mm, y (lateral), camera [s]', '{:.1f}', False),
           ('cam_set_xy', 'recovery: |dx,dy| < 5 mm, camera [s]', '{:.1f}', False),
           ('lid_set_x', 'settling to 5 mm, x, lidar [s]', '{:.1f}', False), ('lid_set_y', 'settling to 5 mm, y, lidar [s]', '{:.1f}', False)]
SETTLE_KEYS = ('cam_set_x', 'cam_set_y', 'cam_set_xy', 'lid_set_x', 'lid_set_y')


def steady14(label):
    """Lateral behaviour in the first steady stretch of a run, belt start + 15 s .. + 29 s (before the protocol's x step, no box): lidar y [mm] and yaw [deg]."""
    import quicklook as q
    bag = [g for dd in bx.BAGDIRS for g in sorted(glob.glob(f'{dd}/run_*_{label}')) if os.path.isfile(os.path.join(g, 'metadata.yaml'))]
    if not bag:
        return None
    d, cnt, t0, dur = q.read(bag[-1])
    st = [(t - t0, m.speed) for t, m in d['/treadmill/state']]
    on = [t for t, v in st if v > 0.05]
    if not on:                                           # no FTMS state in this bag: belt start from the belt-speed estimate
        est = d['/treadmill/estimate']
        vb = np.array([m.belt_speed for _, m in est]); te_ = np.array([t - t0 for t, _ in est])
        sm = np.convolve(vb, np.ones(25) / 25, 'same')
        on = [te_[np.argmax(sm > 0.1)]] if (sm > 0.1).any() else []
        if not on:
            print(f'steady14: {label}: belt never ran', file=sys.stderr)
            return None
    lp = [(t - t0, m) for t, m in d['/treadmill/lidar_pose'] if m.valid]
    t = np.array([a for a, _ in lp]); y = 1e3 * np.array([m.y for _, m in lp]); yaw = np.degrees([m.yaw for _, m in lp])
    w = (t >= on[0] + 15) & (t <= on[0] + 29)
    if w.sum() < 50:
        return None
    return {'y_std': float(np.std(y[w])), 'y_p2p': float(np.ptp(y[w])), 'y_max': float(np.abs(y[w]).max()), 'y_mean': float(y[w].mean()), 'yaw_std': float(np.std(yaw[w]))}


STEADY_RUNS = [('adrc', ['proto_adrc_10_r1', 'proto_adrc_10_r2', 'proto_adrc_10_r3', 'fast15_adrc_r1']), ('pid', ['proto_pid_10_r1', 'proto_pid_10_r2', 'proto_pid_10_r3', 'fast15_pid_r1']),
               ('smc', ['proto_smc_10_r1', 'proto_smc_10_r2', 'proto_smc_10_r3', 'fast15_smc_r1']), ('pidslow', ['box25_pidslow_r1', 'box25_pidslow_r2'])]


def collect():
    rows, runs = [], []
    for lab in discover():
        R = bx.load(lab, -0.002)
        u, v, ru, rv = bx.axes_from_motion(R)
        hits, ev = find_hits(R)
        bt = [t for t, m in R['ev'] if m.startswith('barrier')]
        ft = [t for t, m in R['ev'] if m.split(',')[0] in FAULT_STATES]
        ht = [t for t, m in R['ev'] if m.split(',')[0] == 'hold']
        b0 = R['belt'][0]
        lay0 = min(ev) if ev else R['belt'][1]
        w = (R['lid_t'] >= b0 + 12) & (R['lid_t'] <= lay0 - 2)
        if w.sum() > 60:
            tt, yy, ww_ = R['lid_t'][w], R['lid'][w, 1], R['lid'][w, 2]
            sl = np.polyfit(tt, yy, 1)[0] * 60 if tt[-1] - tt[0] > 8 else np.nan
            steady = {'win': (float(tt[0]), float(tt[-1])), 'y_rms': float(np.std(yy)), 'y_p2p': float(np.ptp(yy)), 'y_max': float(np.abs(yy).max()), 'y_mean': float(yy.mean()),
                      'drift': float(sl), 'yaw_rms': float(np.std(ww_)), 'n': int(w.sum())}
        else:
            steady = None
        runs.append({'pre_impact_events': [(round(t_, 1), m_) for t_, m_ in R['ev'] if (m_.startswith('barrier') or m_.split(',')[0] in FAULT_STATES) and t_ < (min(min(h['lay'] + [h['hit']]) for h in hits) if hits else 1e9)],
                     'impact_fault': any(any(min(h['lay'] + [h['hit']]) <= t_ <= h['hit'] + W_OSC for h in hits) for t_, m_ in R['ev'] if m_.split(',')[0] in FAULT_STATES),
                     'fault_any': any(t_ for t_, m_ in R['ev'] if m_.split(',')[0] in FAULT_STATES), 'n_barrier': sum(1 for t_, m_ in R['ev'] if m_.startswith('barrier')),
                     'barrier_pre': [round(t_, 1) for t_, m_ in R['ev'] if m_.startswith('barrier') and t_ < (min(ev) if ev else 1e9)], 'q': qinfo(lab), 'steady': steady, 'lab': lab, 'ctrl': ctrl_of(lab), 'ev': ev, 'hits': [h['hit'] for h in hits], 'belt': R['belt'], 'src': R['cam_src'], 'found': R['cam_found'], 'ru': ru, 'rv': rv})
        for i, h in enumerate(hits):
            nxt = hits[i + 1]['hit'] if i + 1 < len(hits) else None
            th = h['hit']
            k = (R['sup_t'] >= th - 2) & (R['sup_t'] <= th)
            states = sorted(set(R['sup'][k])) if k.any() else ['?']
            normal = states == ['normal'] and not any(f < th for f in ft)
            prev = hits[i - 1]['hit'] if i else R['belt'][0]
            M = hit_metrics(R, h, nxt, u, v)
            lay0 = min(h['lay']) if h['lay'] else th
            k0 = (R['sup_t'] >= lay0 - 2) & (R['sup_t'] <= lay0)
            normal_lay = (sorted(set(R['sup'][k0])) == ['normal'] if k0.any() else False) and not any(f < lay0 for f in ft)
            M.update(normal_lay=normal_lay, barrier_d=any(lay0 <= t <= th + W_OSC for t in bt), fault_d=any(lay0 <= t <= th + W_OSC for t in ft),
                     pre_events=[round(t, 1) for t in bt + ft if (hits[i - 1]['hit'] + W_OSC if i else R['belt'][0]) <= t < lay0])
            M.update(run=lab, ctrl=ctrl_of(lab), normal=normal, states=','.join(states),
                     barrier10=any(th <= t <= th + W_OSC for t in bt), hold10=any(th <= t <= th + W_OSC for t in ht), fault10=any(th <= t <= th + W_OSC for t in ft),
                     pre=any(prev <= t < th for t in bt + ft), lay=[round(e, 1) for e in h['lay']], k=i + 1)
            rows.append(M)
    return rows, runs


CONCLUSION = '''
## Conclusion (13 Nov, hit-based timing; 11 box runs: lateral-fast = tuned PID r2-r4 + SMC r2-r4, lateral-slow = ADRC r2-r4 + pidslow r1-r2)

1. **Faults follow the lateral-bandwidth grouping, not ADRC** (pidslow's bandwidth is ADRC's by design and in the model with the identified plant, but not measured on hardware: `analysis/lateral/results/lateral_validation.md`). Safety fault (estop / fault_*) in 5 of 6 lateral-fast runs (SMC r3 is the clean one) against 0 of 5 lateral-slow runs: run-level Fisher p = 0.015 (6/7 against 0/5 with the 11 Nov box25_pid_r1 as a 7th fast run: also 0.015).
   **Without box25_smc_r4 (late localizer): 4/5 against 0/5, p = 0.048; per hit 4/10 against 0/10, p = 0.087** (all hits: 5/12 against 0/10, p = 0.040): borderline, the run-level result does not hold up at the hit level once SMC r4 is out. pidslow (the same tuned PID, only wn 0.226 / zeta 1.0) had no fault in 2 runs.
2. **Quiet steering and small yaw are the same grouping effect (primary evidence, see the final statistics above):** w_cmd peak 0.084 against 0.008 rad/s (without SMC r4 0.092 against 0.008; RMS 0.033 against 0.004), yaw peak-to-peak 2.2 (2.3) against 0.9 deg, p < 0.001 in both versions; v_cmd peak 0.20 (0.22) against 0.13 m/s, p = 0.04 (0.03).
   **Not shown:** the lateral excursion itself (lidar peak-to-peak 33 against 29 mm, p = 0.58 / 0.63, tilt artefact; camera 23 against 17 mm exists only for r2-r3, 6 against 4 hits, p = 0.17), tilt, settling in x or y (about 13 s / 8 s for both groups), barrier touches.
3. **Cost of the slow lateral loop (steady state):** it does not keep the centre line. pidslow sat 5.6 / 7.1 mm off to one side over the first steady stretch (max |y| 8.8 / 12.3 mm against 4.6-6.1 for ADRC / PID / SMC) and r2 drifted into the side barrier at 44.2 s before any box;
   ADRC is as quiet and stays centred (y mean about 0 at 1.0 km/h, one 1.5 km/h run -4.4 mm; std 1.5 mm): the observer, not the bandwidth, holds the centre line.
4. **SMC r4 (belt-start -96.8 mm, fault at 44.8 s) ran with a late localizer:** lidar_pose age median 316 ms, p95 408 ms (`ages CHECK`), against about 155 ms for the earlier runs, i.e. about +160 ms, more than the +100 ms of the delay test (SMC -54 -> -65 mm in Gazebo).
   Battery 25.66 V is not implicated (other late runs at 25.7-26.2 V: ADRC r4 -123 mm, PID r4 -63, SMC r3 -52).
5. **Day-long drift of the localizer and ZED body tracking:** latency p95 56 ms (17:02 UTC) -> 89-111 (17:25-17:58) -> 108-124 ms (19:07-19:20), lidar_pose age p95 160-270 -> 320-410 ms. Body tracking was switched off at runtime at 16:54 UTC and was **ON after both reboots (18:26 and 19:01 UTC = 21:26 and 22:01 local)**;
   all six runs of 19:07-19:20 ran with it on (skeletons about 30 Hz, ZED container 190 % CPU at 19:24 UTC), see the run table. A likely contributor to the later latency, **not proven**: the first rise (56 -> 90+) came before any reboot.
   **Latency confound (one line):** 3 of 5 slow runs (pidslow r1, r2, ADRC r4) and 3 of 6 fast runs (PID r4, SMC r3, SMC r4) ran after the reboots with BT on and 108-124 ms latency, and faults occurred in the fast group both before (PID r2, r3, SMC r2: ~100 ms) and after (PID r4, SMC r4) the reboots and in the slow group in neither, so latency does not explain the fault difference, but it is not controlled.
'''

WHAT_CHANGED = '''
> **What changed (hit-based recompute).** The "IMU event" used before (first strong sample of the high-passed z acceleration) is the box being **laid on the belt by hand** (seen in the video); the box reaches the wheels 1-4 s later
> (first |hp az| > 3 m/s^2 after the event). Counting laying events as impacts double counted every drop and started every clock too early. 13 Nov normal-mode impacts ADRC 6 -> 4 hits, PID 3 -> 1, SMC 1 -> 1;
> the earlier impact-level Fisher p = 0.033 (ADRC 0/6 against 3/4) does not survive (0.067 at best); the run-level group test above replaces it. Times (settling, windows, fault-within-10 s) are counted from the hit.
> Camera numbers exist only for ADRC r2-r3, PID r2-r3, SMC r2 (the later runs have no OAK-D recording). A lidar-outage `hold` is not counted as a fault.
'''


READING = '''
## Notes on the per-controller tables below

- **pidslow against ADRC:** w_cmd peak 0.004 (0.002-0.007) against 0.010 rad/s, yaw peak-to-peak 0.6 against 1.1 deg: the slowed PID is as quiet as ADRC (quieter), faults 0/4 hits; the tuned PID 0.13 rad/s, 2.4-2.6 deg, SMC 0.07, 1.9.
- Parameter timeline (local): slow 22:04 for pidslow_r1, restored 1.0 / 0.8 at 22:10, slow again at ~22:12 for pidslow_r2 (live check 22:13:50 read 0.2262 / 1.0), restored and confirmed 1.0 / 0.8 at 22:16 before pid_r4.
- The hit time has an uncertainty of 1-2 s (the barrier / fault often precedes the IMU z hit: the box probably touches sideways first); the tests ignore clustering by run; camera axes come from the camera's own motion; camera yaw is not used.
'''


def cliffs_delta(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return float((np.sign(a[:, None] - b[None, :])).mean())


def wilson(k, n, z=1.96):
    if n == 0:
        return (np.nan, np.nan)
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def cluster_boot(hits_f, hits_s, key, B=20000, seed=1):
    """Run-clustered bootstrap: resample runs (with their hits) within each group; returns (diff, CI), (ratio, CI) of the hit means fast / slow."""
    rng = np.random.default_rng(seed)
    rf = {}; rs = {}
    for m in hits_f:
        rf.setdefault(m['run'], []).append(m[key])
    for m in hits_s:
        rs.setdefault(m['run'], []).append(m[key])
    Fr, Sr = list(rf.values()), list(rs.values())
    mf = np.mean([v for r in Fr for v in r]); ms_ = np.mean([v for r in Sr for v in r])
    D, Q = [], []
    for _ in range(B):
        a = [v for i in rng.integers(0, len(Fr), len(Fr)) for v in Fr[i]]; b = [v for i in rng.integers(0, len(Sr), len(Sr)) for v in Sr[i]]
        D.append(np.mean(a) - np.mean(b)); Q.append(np.mean(a) / max(np.mean(b), 1e-12))
    return (mf - ms_, np.percentile(D, [2.5, 97.5])), (mf / ms_, np.percentile(Q, [2.5, 97.5])), mf, ms_


def paper_section(rows, runs):
    """Final form for the paper: steering / yaw first (effect sizes, CIs), faults second."""
    out = ['\n## Final statistics for the paper (13 Nov box block; lateral-fast = tuned PID r2-r4 + SMC r2-r4, lateral-slow = ADRC r2-r4 + pidslow r1-r2; hit-based timing)\n']
    out.append('Effect sizes on all hits; 95 % CIs by a run-clustered bootstrap (runs resampled with their hits, 20 000 draws: the hits of one run are not independent); Cliff\'s delta on hits (1 = every fast hit above every slow hit); '
               'Mann-Whitney exact p on hits and on the per-run means. Each version with and without box25_smc_r4 (localizer +160 ms).\n')
    for excl in (None, 'box25_smc_r4'):
        gh = [m for m in rows if group_of(m['run']) and m['run'] != excl]
        F = [m for m in gh if group_of(m['run']) == 'fast']; S = [m for m in gh if group_of(m['run']) == 'slow']
        tag = 'all 11 runs' if excl is None else 'without box25_smc_r4'
        out.append(f'\n### Primary: steering and yaw ({tag}; hits fast {len(F)} in {len({m["run"] for m in F})} runs, slow {len(S)} in {len({m["run"] for m in S})} runs)\n')
        out.append('| metric | fast mean | slow mean | difference fast - slow [95 % CI] | ratio fast / slow [95 % CI] | Cliff\'s delta | p (hits) | p (run means) |')
        out.append('|---|---:|---:|---|---|---:|---:|---:|')
        for key, nm, f_ in (('w_pk', 'w_cmd peak, 5 s after the hit [rad/s]', '{:.3f}'), ('w_rms', 'w_cmd RMS, 5 s [rad/s]', '{:.3f}'), ('yaw_p2p', 'yaw peak-to-peak, 0.3-10 s, lidar [deg]', '{:.2f}'),
                            ('v_pk', 'v_cmd peak deviation, 5 s [m/s]', '{:.3f}')):
            (d, dci), (q_, qci), mf, ms_ = cluster_boot(F, S, key)
            a = [m[key] for m in F]; b = [m[key] for m in S]
            ra = [np.mean([m[key] for m in F if m['run'] == r]) for r in {m['run'] for m in F}]; rb = [np.mean([m[key] for m in S if m['run'] == r]) for r in {m['run'] for m in S}]
            p_h = float(mannwhitneyu(a, b, alternative='two-sided', method='exact').pvalue); p_r = float(mannwhitneyu(ra, rb, alternative='two-sided', method='exact').pvalue)
            out.append(f'| {nm} | {f_.format(mf)} | {f_.format(ms_)} | {f_.format(d)} [{f_.format(dci[0])} .. {f_.format(dci[1])}] | {q_:.1f} [{qci[0]:.1f} .. {qci[1]:.1f}] | {cliffs_delta(a, b):+.2f} | {fmtp(p_h)[2:] if p_h >= 0.001 else "< 0.001"} | {fmtp(p_r)[2:] if p_r >= 0.001 else "< 0.001"} |')
        fr = [r for r in runs if group_of(r['lab']) == 'fast' and r['lab'] != excl]; sr = [r for r in runs if group_of(r['lab']) == 'slow']
        out.append(f'\n**Secondary: safety faults ({tag})** (estop / fault_*; impact-related = in [laying, hit + 10 s] of a drop; pre-impact = before the first laying event of the run; Wilson 95 % intervals):\n')
        out.append('| level | definition | lateral-fast | lateral-slow | Fisher p |')
        out.append('|---|---|---|---|---:|')
        for lvl, defn, fk, sk in (('run', 'any fault in the run', sum(r['fault_any'] for r in fr), sum(r['fault_any'] for r in sr)),
                                  ('run', 'impact-related fault', sum(r['impact_fault'] for r in fr), sum(r['impact_fault'] for r in sr))):
            wf, ws = wilson(fk, len(fr)), wilson(sk, len(sr))
            out.append(f'| {lvl} | {defn} | {fk}/{len(fr)} ({wf[0]:.2f}-{wf[1]:.2f}) | {sk}/{len(sr)} ({ws[0]:.2f}-{ws[1]:.2f}) | {fisher_two_sided(fk, len(fr), sk, len(sr)):.3f} |')
        fh, sh = sum(m['fault_d'] for m in F), sum(m['fault_d'] for m in S)
        wf, ws = wilson(fh, len(F)), wilson(sh, len(S))
        out.append(f'| hit | fault in [laying, hit + 10 s] | {fh}/{len(F)} ({wf[0]:.2f}-{wf[1]:.2f}) | {sh}/{len(S)} ({ws[0]:.2f}-{ws[1]:.2f}) | {fisher_two_sided(fh, len(F), sh, len(S)):.3f} |')
        pre = [(r['lab'], r['pre_impact_events']) for r in fr + sr if r['pre_impact_events']]
        out.append('\nPre-impact events (before the first laying event; not counted as impact-related): ' + ('; '.join(f'{l}: ' + ', '.join(f'{t} {m}' for t, m in e) for l, e in pre) if pre else 'none') + '.')
    out.append('\n**Latency / ZED confound (one line):** 3 of 5 slow runs and 3 of 6 fast runs ran after the 18:26 / 19:01 UTC reboots with ZED body tracking on and localizer latency p95 108-124 ms; faults occurred in the fast group before and after the reboots and in the slow group in neither, so latency does not explain the fault difference, but it is not controlled.\n')
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(HERE, 'results', 'box_20261113.md'))
    a = ap.parse_args()
    rows, runs = collect()
    f1 = lambda x, fm='{:.1f}': 'n/s' if (isinstance(x, float) and np.isnan(x)) else fm.format(x)
    fc = lambda M, k, fm='{:.1f}': '-' if M['nocam'] else f1(M[k], fm)
    out = ['## HIT-BASED RE-ANALYSIS (supersedes the event-based tables below)\n']
    out.append('Hit = first IMU z high-pass sample > 3 m/s^2 after a laying event (see `box_hits_20261113.py` for the exact definitions); all times (settling, oscillation windows, commands, tilt, fault-within-10 s) are counted from the hit; '
               'baseline = median 5-1 s before the earliest laying event of the hit. Camera: 13 Nov from `tag_pose_treadmill.csv` (frame unverified: lateral / along axes from the camera\'s own motion), 11 Nov from the video on the '
               'principal axes of the tag motion (no calibration: no camera yaw / tilt).\n')
    out.append('### Laying events and hits per run\n')
    out.append('| run | laying / other IMU events in the belt run [s] | hits [s] | camera source, found |')
    out.append('|---|---|---|---|')
    for r in runs:
        out.append(f'| {r["lab"]} | {", ".join(f"{e:.1f}" for e in r["ev"])} | {", ".join(f"{h:.1f}" for h in r["hits"]) or "none"} | {r["src"].split(" (")[0]}, {100 * r["found"]:.0f} % |')
    # ---------------- lateral-fast vs lateral-slow (13 Nov) ----------------
    gr = {r['run']: group_of(r['run']) for r in rows}
    gruns = [r for r in runs if group_of(r['lab'])]
    out.append('\n### Per run, 13 Nov box block: lateral-FAST (tuned PID r2-r4, SMC r2-r4: lateral wn 1.0 / lam_y 0.7) against lateral-SLOW (ADRC r2-r4 wc_y 0.226, pidslow r1-r2 wn 0.226)\n')
    out.append('| run | group | any safety fault in the run (estop / fault_*) | barrier events | hits | hits with a fault in the drop | w_cmd pk / rms (mean over hits) [rad/s] | yaw p-p lidar [deg] | lateral p-p lidar [mm] | belt-start x peak [mm] | battery start [V] | localizer latency p95 [ms] | lidar_pose age med / p95 [ms] | ZED body tracking |')
    out.append('|---|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---|---|')
    for r in sorted(gruns, key=lambda r: (r['q'] or {}).get('hhmm', '')):
        hs = [m for m in rows if m['run'] == r['lab']]
        q_ = r['q'] or {}
        ag = q_.get('age')
        out.append(f'| {r["lab"]} | {group_of(r["lab"])} | {"YES" if r["fault_any"] else "no"} | {r["n_barrier"]} | {len(hs)} | {sum(1 for m in hs if m["fault_d"])} | '
                   f'{np.mean([m["w_pk"] for m in hs]):.3f} / {np.mean([m["w_rms"] for m in hs]):.3f} | {np.mean([m["yaw_p2p"] for m in hs]):.2f} | {np.mean([m["lid_lat_p2p"] for m in hs]):.0f} | '
                   f'{q_.get("bs", np.nan):+.1f} | {q_.get("bat", np.nan):.2f} | {q_.get("lat", np.nan):.0f} | {"-" if not ag else f"{ag[0]:.0f} / {ag[1]:.0f}" + (" CHECK" if ag[2] == "CHECK" else "")} | {bt_state(q_.get("hhmm", "000000"))} |')
    for lab_, inc11 in (('13 Nov runs only', False), ('including the 11 Nov box25_pid_r1 as a lateral-fast run (the 6/7 of the quick-look count)', True)):
        fast = [r for r in gruns if group_of(r['lab']) == 'fast'] + ([r for r in runs if r['lab'] == 'box25_pid_r1'] if inc11 else [])
        slow = [r for r in gruns if group_of(r['lab']) == 'slow']
        fy, sy = sum(r['fault_any'] for r in fast), sum(r['fault_any'] for r in slow)
        out.append(f'\nRun-level Fisher exact (any safety fault in the run), {lab_}: lateral-fast {fy}/{len(fast)} against lateral-slow {sy}/{len(slow)}: two-sided p = {fisher_two_sided(fy, len(fast), sy, len(slow)):.4f}'
                   f' (fast runs without a fault: {", ".join(r["lab"] for r in fast if not r["fault_any"]) or "none"})')
    gh = [m for m in rows if gr.get(m['run'])]
    out.append('\n### Per hit, lateral-fast against lateral-slow (all hits of the 13 Nov block; camera columns only where an OAK-D recording exists)\n')
    out.append(f'n hits: fast {sum(1 for m in gh if gr[m["run"]] == "fast")} in {len({m["run"] for m in gh if gr[m["run"]] == "fast"})} runs, slow {sum(1 for m in gh if gr[m["run"]] == "slow")} in {len({m["run"] for m in gh if gr[m["run"]] == "slow"})} runs. Cells: mean [min .. max]; Mann-Whitney exact two-sided p.\n')
    out.append('| metric | lateral-fast | lateral-slow | p |')
    out.append('|---|---|---|---:|')
    GM = [('w_pk', 'w_cmd peak 5 s [rad/s]', '{:.3f}'), ('w_rms', 'w_cmd RMS 5 s [rad/s]', '{:.3f}'), ('yaw_p2p', 'yaw peak-to-peak 0.3-10 s, lidar [deg]', '{:.2f}'),
          ('lid_lat_p2p', 'lateral peak-to-peak, lidar [mm]', '{:.0f}'), ('cam_lat_p2p', 'lateral peak-to-peak, camera [mm]', '{:.0f}'), ('v_pk', 'v_cmd peak deviation [m/s]', '{:.3f}'),
          ('imu_tilt', 'tilt peak, IMU [deg]', '{:.1f}'), ('lid_set_x', 'settling x to 5 mm, lidar [s] (n/s = window)', '{:.1f}'), ('lid_set_y', 'settling y to 5 mm, lidar [s] (n/s = window)', '{:.1f}')]
    for key, name, fm in GM:
        cells, vals = [], []
        for g_ in ('fast', 'slow'):
            xs = [m for m in gh if gr[m['run']] == g_]
            x = np.array([(m[key] if not np.isnan(m[key]) else m['win_set']) if key.endswith(('set_x', 'set_y')) else m[key] for m in xs], float)
            x = x[np.isfinite(x)]
            vals.append(x)
            cells.append('-' if not len(x) else f'{fm.format(x.mean())} [{fm.format(x.min())} .. {fm.format(x.max())}] (n {len(x)})')
        pv = float(mannwhitneyu(vals[0], vals[1], alternative='two-sided', method='exact').pvalue) if len(vals[0]) >= 2 and len(vals[1]) >= 2 else float('nan')
        out.append(f'| {name} | {cells[0]} | {cells[1]} | {pv:.3f} |')
    for lab_, key in (('fault in the drop (laying .. hit + 10 s)', 'fault_d'), ('barrier in the drop', 'barrier_d')):
        fa = [m for m in gh if gr[m['run']] == 'fast']; sl = [m for m in gh if gr[m['run']] == 'slow']
        ay, by = sum(m[key] for m in fa), sum(m[key] for m in sl)
        out.append(f'\nHit-level Fisher, {lab_}: lateral-fast {ay}/{len(fa)} against lateral-slow {by}/{len(sl)}: p = {fisher_two_sided(ay, len(fa), by, len(sl)):.4f}')
    out.append('\n### With and without box25_smc_r4 (lidar_pose age median 316 ms, about +160 ms: the one run with a clearly late localizer)\n')
    out.append('| result | all 11 runs | without box25_smc_r4 |')
    out.append('|---|---|---|')
    def gsum(excl_lab):
        fastr = [r for r in gruns if group_of(r['lab']) == 'fast' and r['lab'] != excl_lab]; slowr = [r for r in gruns if group_of(r['lab']) == 'slow']
        fh = [m for m in gh if gr[m['run']] == 'fast' and m['run'] != excl_lab]; sh = [m for m in gh if gr[m['run']] == 'slow']
        fy, sy = sum(r['fault_any'] for r in fastr), sum(r['fault_any'] for r in slowr)
        hy, hs_ = sum(m['fault_d'] for m in fh), sum(m['fault_d'] for m in sh)
        res = {'run': f'fast {fy}/{len(fastr)} against slow {sy}/{len(slowr)}, p = {fisher_two_sided(fy, len(fastr), sy, len(slowr)):.3f}',
               'hit': f'fast {hy}/{len(fh)} against slow {hs_}/{len(sh)}, p = {fisher_two_sided(hy, len(fh), hs_, len(sh)):.3f}'}
        for key, nm, fm in (('w_pk', 'w_cmd peak [rad/s]', '{:.3f}'), ('w_rms', 'w_cmd RMS [rad/s]', '{:.3f}'), ('yaw_p2p', 'yaw peak-to-peak [deg]', '{:.2f}'),
                            ('v_pk', 'v_cmd peak deviation [m/s]', '{:.3f}'), ('lid_lat_p2p', 'lateral peak-to-peak, lidar [mm]', '{:.0f}')):
            a_ = np.array([m[key] for m in fh], float); b_ = np.array([m[key] for m in sh], float)
            res[key] = f'{fm.format(a_.mean())} against {fm.format(b_.mean())}, p {fmtp(float(mannwhitneyu(a_, b_, alternative="two-sided", method="exact").pvalue))} (n {len(a_)} / {len(b_)})'
        return res
    ga, gb = gsum(None), gsum('box25_smc_r4')
    for key, nm in (('run', 'run-level fault (estop / fault_*)'), ('hit', 'hit-level fault in the drop'), ('w_pk', 'w_cmd peak, fast against slow'), ('w_rms', 'w_cmd RMS'), ('yaw_p2p', 'yaw peak-to-peak'),
                    ('v_pk', 'v_cmd peak deviation'), ('lid_lat_p2p', 'lateral peak-to-peak, lidar')):
        out.append(f'| {nm} | {ga[key]} | {gb[key]} |')
    out.append('\n### Day-long trend of the localizer latency and the lidar_pose age (all 13 Nov quick-look files, UTC)\n')
    out.append('| time UTC | run | localizer latency p95 [ms] | lidar_pose age median / p95 [ms] | flag | belt-start x peak [mm] | battery start [V] | ZED body tracking |')
    out.append('|---|---|---:|---|---|---:|---:|---|')
    for fq in sorted(glob.glob(f'{bx.BAGDIRS[0]}/run_20261113_*.quicklook.txt')):
        lab_ = '_'.join(os.path.basename(fq).replace('.quicklook.txt', '').split('_')[3:])
        q_ = qinfo(lab_)
        ag = q_.get('age')
        hh = q_['hhmm']
        out.append(f'| {hh[:2]}:{hh[2:4]} | {lab_} | {q_.get("lat", np.nan):.0f} | {"-" if not ag else f"{ag[0]:.0f} / {ag[1]:.0f}"} | {"-" if not ag else ag[2]} | {q_.get("bs", np.nan):+.1f} | {q_.get("bat", np.nan):.2f} | {bt_state(hh)} |')
    out.append('\n### Steady state before the first laying event (lidar pose, belt start + 15 s .. first laying event - 2 s): the cost of a slow lateral loop\n')
    out.append('| run | window [s] | y mean [mm] | y std | y p-p | max abs y | y drift [mm/min] | yaw std [deg] | barrier before the first laying event [s] |')
    out.append('|---|---|---:|---:|---:|---:|---:|---:|---|')
    for r in runs:
        st = r['steady']
        if st:
            dr = 'n/a' if np.isnan(st['drift']) else f'{st["drift"]:+.1f}'
            out.append(f'| {r["lab"]} | {st["win"][0]:.0f}-{st["win"][1]:.0f} ({st["win"][1] - st["win"][0]:.0f} s) | {st["y_mean"]:+.1f} | {st["y_rms"]:.1f} | {st["y_p2p"]:.1f} | {st["y_max"]:.1f} | {dr} | {st["yaw_rms"]:.2f} | {", ".join(map(str, r["barrier_pre"])) or "-"} |')
        else:
            out.append(f'| {r["lab"]} | too short (belt start + 15 s .. first laying event - 2 s < 5 s) | | | | | | | {", ".join(map(str, r["barrier_pre"])) or "-"} |')
    out.append('\n### Steady lateral behaviour, first steady stretch of each run (belt start + 15 s .. + 29 s, lidar pose, no box yet; proto = 1.0 km/h 11 Nov, fast15 = 1.5 km/h 13 Nov, pidslow 1.0 km/h)\n')
    out.append('| controller | run | y std [mm] | y p-p | max abs y | y mean | yaw std [deg] |')
    out.append('|---|---|---:|---:|---:|---:|---:|')
    agg = {}
    for c, labs in STEADY_RUNS:
        for lab in labs:
            r_ = None if os.environ.get('BOX_SKIP_STEADY') else steady14(lab)
            if r_:
                out.append(f'| {c} | {lab} | {r_["y_std"]:.2f} | {r_["y_p2p"]:.1f} | {r_["y_max"]:.1f} | {r_["y_mean"]:+.1f} | {r_["yaw_std"]:.3f} |')
                agg.setdefault(c, []).append(r_)
    out.append('\nMean per controller: ' + '; '.join(f'{c.upper()} (n {len(v)}) y std {np.mean([x["y_std"] for x in v]):.2f} mm, p-p {np.mean([x["y_p2p"] for x in v]):.1f}, max |y| {np.mean([x["y_max"] for x in v]):.1f}, yaw std {np.mean([x["yaw_std"] for x in v]):.3f} deg' for c, v in agg.items()))
    out.append('\n### Per hit\n')
    out.append('| run | # | hit [s] | laid [s] | supervisor before | normal-mode (at hit; at laying) | pre-hit event | barrier / fault in 10 s (drop: laid..+10 s) | cam d / along / lateral [mm] | lat p2p cam / lidar | y zc cam / lidar | yaw pk / p2p / zc | tilt cam / IMU | v pk / rms | w pk / rms | settle x / y / xy cam [s] | settle x / y lidar | win [s] |')
    out.append('|---|---:|---:|---|---|---|---|---|---|---:|---|---|---|---|---|---|---|---:|')
    for M in rows:
        out.append(f'| {M["run"]} | {M["k"]} | {M["th"]:.1f} | {", ".join(map(str, M["lay"])) or "-"} | {M["states"]} | {"YES" if M["normal"] else "no"}; {"yes" if M["normal_lay"] else "no"} | {"yes" if M["pre"] else "-"} | '
                   f'{"B" if M["barrier10"] else "-"}{"F" if M["fault10"] else ""}{"H" if M["hold10"] else ""} ({"B" if M["barrier_d"] else "-"}{"F" if M["fault_d"] else ""}) | {M["cam_d"]:.0f} / {M["cam_along_pk"]:+.0f} / {M["cam_lat_pk"]:+.0f} | {M["cam_lat_p2p"]:.0f} | {M["cam_lat_zc"]} / {M["lid_lat_zc"]} | '
                   f'{M["yaw_pk"]:+.2f} / {M["yaw_p2p"]:.2f} / {M["yaw_zc"]} | {fc(M, "cam_tilt")} / {M["imu_tilt"]:.1f} | {M["v_pk"]:.3f} / {M["v_rms"]:.3f} | {M["w_pk"]:.3f} / {M["w_rms"]:.3f} | '
                   f'{fc(M, "cam_set_x")} / {fc(M, "cam_set_y")} / {fc(M, "cam_set_xy")} | {f1(M["lid_set_x"])} / {f1(M["lid_set_y"])} | {M["win_set"]:.0f}{"*" if M["trunc"] else ""} |')
    out.append('\nB = barrier event in [hit, hit + 10 s], F = fault (estop / fault_*), H = lidar-outage hold (not a fault); n/s = not settled inside the window; * = window cut by the next hit. "pre-hit event" = a barrier / fault between the previous hit (or belt start) and the hit.\n')

    cmp_runs = [r for r in rows if r['run'].startswith('box25_') and r['run'].endswith(('_r2', '_r3', '_r4', '_r1')) and r['run'] not in ('box25_pid_r1',)]
    sets = {'NORMAL-MODE hits (normal at the hit), 13 Nov block + pidslow': [r for r in cmp_runs if r['normal']],
            'hits of drops that STARTED in normal mode (normal at the laying event; the fault may come before the IMU hit)': [r for r in cmp_runs if r['normal_lay']], 'ALL hits, same runs': cmp_runs}
    for title, rr in sets.items():
        ctrls = [c for c in ('adrc', 'pid', 'smc', 'pidslow') if any(r['ctrl'] == c for r in rr)]
        out.append(f'\n### Per controller: {title}\n')
        out.append('n hits: ' + ', '.join(f'{c.upper()} {sum(1 for r in rr if r["ctrl"] == c)} in {len({r["run"] for r in rr if r["ctrl"] == c})} runs' for c in ctrls) +
                   '. Cells: mean [min .. max] (n/s settling = counted as the window length, number given); Mann-Whitney exact two-sided p, ADRC against PID+SMC (PIDSLOW is not in the comparison group).\n')
        out.append('| metric | ' + ' | '.join(c.upper() for c in ctrls) + ' | p (ADRC vs PID+SMC) |')
        out.append('|---|' + '---|' * len(ctrls) + '---:|')
        for key, name, fm, ab in METRICS:
            cell, vals = {}, {}
            for c in ctrls:
                xs = [r for r in rr if r['ctrl'] == c]
                x = np.array([(r[key] if not np.isnan(r[key]) else r['win_set']) if key in SETTLE_KEYS else r[key] for r in xs], float)
                ns = sum(1 for r in xs if key in SETTLE_KEYS and np.isnan(r[key]))
                vals[c] = x
                ok = x[np.isfinite(x)]
                cell[c] = '-' if not len(ok) else f'{fm.format(ok.mean())} [{fm.format(ok.min())} .. {fm.format(ok.max())}]' + (f' ({ns} n/s)' if ns else '')
            other = np.concatenate([vals[c] for c in ctrls if c in ('pid', 'smc')]) if any(c in vals for c in ('pid', 'smc')) else np.array([])
            pv = float('nan')
            if 'adrc' in vals and len(vals['adrc']) >= 2 and len(other) >= 2 and np.isfinite(vals['adrc']).all() and np.isfinite(other).all():
                pa, pb = (np.abs(vals['adrc']), np.abs(other)) if ab else (vals['adrc'], other)
                pv = float(mannwhitneyu(pa, pb, alternative='two-sided', method='exact').pvalue)
            out.append(f'| {name} | ' + ' | '.join(cell[c] for c in ctrls) + f' | {pv:.2f} |')
        for lab_, key in (('fault in 10 s after the hit', 'fault10'), ('fault in the drop (laying .. hit + 10 s)', 'fault_d'), ('barrier in the drop', 'barrier_d'), ('fault OR barrier in the drop', None)):
            fl = lambda r, key=key: (r['fault_d'] or r['barrier_d']) if key is None else r[key]
            A = [r for r in rr if r['ctrl'] == 'adrc']; O = [r for r in rr if r['ctrl'] in ('pid', 'smc')]
            if A and O:
                ay, by = sum(fl(r) for r in A), sum(fl(r) for r in O)
                runs_a = {r['run'] for r in A}; runs_o = {r['run'] for r in O}
                ra = sum(any(fl(r) for r in A if r['run'] == x) for x in runs_a); ro = sum(any(fl(r) for r in O if r['run'] == x) for x in runs_o)
                out.append(f'\nFisher exact, {lab_}: impact level ADRC {ay}/{len(A)} against PID+SMC {by}/{len(O)}: p = {fisher_two_sided(ay, len(A), by, len(O)):.3f}; '
                           f'run level (a run counts if any of its hits has it) ADRC {ra}/{len(runs_a)} against PID+SMC {ro}/{len(runs_o)}: p = {fisher_two_sided(ra, len(runs_a), ro, len(runs_o)):.3f}')
    out.append('\n### 11 Nov (box25_pid_r1, PID only, different geometry: boxes across and lengthwise from both sides + a hand push; not part of the comparison)\n')
    for M in rows:
        if M['run'] == 'box25_pid_r1':
            out.append(f'- hit {M["k"]} at {M["th"]:.1f} s (laid {M["lay"]}): supervisor {M["states"]}, normal-mode {"yes" if M["normal"] else "no"}, camera d {M["cam_d"]:.0f} mm, lidar d {M["lid_d"]:.0f} mm, '
                       f'barrier {"yes" if M["barrier10"] else "no"}{", hold" if M["hold10"] else ""} / fault {"yes" if M["fault10"] else "no"} in 10 s, w_cmd pk {M["w_pk"]:.3f}, settle xy {fc(M, "cam_set_xy")} s')
    res = '\n'.join(out)
    import subprocess
    old = os.path.join(HERE, 'results', '_event_based.md')
    subprocess.run([sys.executable, os.path.join(HERE, 'box_20261113.py'), '--out', old], check=True, capture_output=True)
    old_txt = open(old).read()
    os.remove(old)
    old_body = old_txt.split('\n', 1)[1] if old_txt.startswith('# ') else old_txt
    final = ('# Box block 13 Nov 2026 (and 11 Nov): OAK-D (ground truth), lidar pose, EKF estimate; hit-based\n' + '\n'.join(paper_section(rows, runs)) + '\n' + CONCLUSION + WHAT_CHANGED + res + '\n' + READING +
             '\n\n# SUPERSEDED: the event-based analysis (laying events counted as impacts), kept for reference\n' + old_body)
    open(a.out, 'w').write(final)
    print(res)


if __name__ == '__main__':
    main()
