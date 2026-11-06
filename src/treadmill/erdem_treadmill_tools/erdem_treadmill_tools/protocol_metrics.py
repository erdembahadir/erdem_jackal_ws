#!/usr/bin/env python3
"""Metrics of the controller comparison protocol (treadmill_matlab docs/comparison_protocol.md, section 5) from a run bag.

Port of treadmill_matlab simulink/comparison/sk_protocol_metrics.m, line for line, so that Simulink, Gazebo and the robot give
the same table (parity check: --sim-csv on the Simulink export, comparison_20261106('export')).  numpy + rosbag2 only: it runs
on the robot for the quick-look after each run.

  ros2 run erdem_treadmill_tools protocol_metrics <bag> [<bag> ...] [--a-max 0.5] [--json]
  ros2 run erdem_treadmill_tools protocol_metrics --sim-csv <export run dir> [...]      # Simulink export (parity check)

Bag inputs (receive time = time base): /treadmill/lidar_pose (x, y, yaw), /treadmill/estimate (belt_speed),
/<ns>/cmd_vel (supervisor output), /treadmill/control_debug (ff, sat_v, sat_w), /treadmill/protocol_event (setpoint
changes and STOP, from protocol_steps), optional /treadmill/oracle_estimate (Gazebo ground truth: metrics on the true pose
as well).  Writes <bag>.protocol_metrics.json next to the bag.
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

# --- protocol constants (simulink/comparison/sk_protocol_constants.m)
VB_DETECT = 0.05
STEADY_LEN = 20.0
STEP_WIN = 20.0
STEP_SS = (15.0, 20.0)
BAND_BELT_X = 5e-3
BAND_STEP = (2.5e-3, 1.0e-3)
SMOOTH = 0.5
AFTER_STOP = 15.0
STEP_NAMES = ('x_out', 'x_back', 'y_out', 'y_back')
STEP_EVENTS = ('step_x_out', 'step_x_back', 'step_y_out', 'step_y_back')

# order and labels of the summary table (same as comparison_20261106.m report)
TABLE = [
    ('ss_x_rms_mm', 'Steady x RMS [mm]'), ('ss_y_rms_mm', 'Steady y RMS [mm]'), ('ss_yaw_rms_deg', 'Steady yaw RMS [deg]'),
    ('bs_x_peak_mm', 'Belt start: x peak [mm]'), ('bs_x_settle_s', 'Belt start: x settling, 5 mm [s]'),
    ('x_out_overshoot_pct', 'x step +50 mm: overshoot [%]'), ('x_out_settle_s', 'x step +50 mm: settling, 2.5 mm [s]'),
    ('x_out_sserr_mm', 'x step +50 mm: steady error [mm]'), ('x_back_overshoot_pct', 'x step back: overshoot [%]'),
    ('x_back_settle_s', 'x step back: settling [s]'), ('y_out_overshoot_pct', 'y step +10 mm: overshoot [%]'),
    ('y_out_settle_s', 'y step +10 mm: settling, 1 mm [s]'), ('y_out_sserr_mm', 'y step +10 mm: steady error [mm]'),
    ('y_back_overshoot_pct', 'y step back: overshoot [%]'), ('y_back_settle_s', 'y step back: settling [s]'),
    ('x_out_cross_mm', 'y peak during the x step [mm]'), ('y_out_cross_mm', 'x peak during the y step [mm]'),
    ('stop_x_peak_mm', 'Console STOP: x peak [mm]'), ('sat_v_pct', 'Saturation v [% of cycles]'),
    ('sat_w_pct', 'Saturation w [% of cycles]'), ('sat_a_pct', 'Supervisor accel. limit [% of cycles]'),
    ('eff_v_rms_mms', 'Effort: RMS(v - ff) [mm/s]'), ('eff_w_rms_mrads', 'Effort: RMS(w) [mrad/s]'),
    ('tv_v_mms2', 'Total variation v [mm/s per s]'), ('tv_w_mrads2', 'Total variation w [mrad/s per s]'),
    ('compute_median_us', 'Computation per cycle, median [us]'), ('compute_p99_us', 'Computation per cycle, p99 [us]'),
    ('compute_max_us', 'Computation per cycle, max [us]')]


# ----------------------------------------------------------------------------------------------------------------------------
# MATLAB equivalents
def movmean_shrink(x, k):
    """movmean(x, k, 'Endpoints', 'shrink') along axis 0: centred window, for even k (k/2 before, k/2 - 1 after)."""
    x = np.asarray(x, float)
    n = len(x)
    if k <= 1 or n == 0:
        return x.copy()
    before = k // 2
    after = k - before - 1
    c = np.concatenate([np.zeros((1,) + x.shape[1:]), np.cumsum(x, axis=0)])
    i = np.arange(n)
    lo = np.maximum(i - before, 0)
    hi = np.minimum(i + after, n - 1) + 1
    cnt = (hi - lo).reshape((-1,) + (1,) * (x.ndim - 1))
    return (c[hi] - c[lo]) / cnt


def interp_previous(tq, t, v):
    """interp1(t, v, tq, 'previous', 'extrap'): value of the last t <= tq; NaN before the first t (MATLAB's 'previous'
    does not extrapolate to the left)."""
    t = np.asarray(t, float)
    v = np.asarray(v, float)
    idx = np.searchsorted(t, tq, side='right') - 1
    out = np.full((len(tq),) + v.shape[1:], np.nan)
    ok = idx >= 0
    out[ok] = v[idx[ok]]
    return out


def rms(x):
    x = np.asarray(x, float)
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else math.nan


def settle(t, ef, band, tref):
    out = np.nonzero(np.abs(ef) > band)[0]
    if len(out) == 0:
        return 0.0
    k = out[-1]
    return math.nan if k == len(t) - 1 else float(t[k + 1] - tref)


def signed_peak(x):
    if len(x) == 0:
        return math.nan
    return float(x[np.argmax(np.abs(x))])


# ----------------------------------------------------------------------------------------------------------------------------
def metrics(D):
    """D: pose_t, pose (n x 3), est_t, vb_hat, cmd_t, v, w, dbg_t, ff, sat_v, sat_w, sp_t, sp (m x 3), t_stop, a_max."""
    m = {}
    sp_t, sp = np.asarray(D['sp_t'], float), np.asarray(D['sp'], float)
    est_t, vb = np.asarray(D['est_t'], float), np.asarray(D['vb_hat'], float)
    k0 = np.nonzero((est_t >= sp_t[0]) & (vb >= VB_DETECT))[0]
    if len(k0) == 0:
        raise ValueError('belt start never detected (belt-speed estimate below 0.05 m/s after engage)')
    t0 = float(est_t[k0[0]])
    m['t0'] = t0
    t = np.asarray(D['pose_t'], float)
    e = np.asarray(D['pose'], float) - interp_previous(t, sp_t, sp)
    e[:, 2] = np.angle(np.exp(1j * e[:, 2]))
    dtp = float(np.median(np.diff(t)))
    nsm = max(1, int(round(SMOOTH / dtp)))
    sm = lambda x: movmean_shrink(x, nsm)          # noqa: E731
    win = lambda a, b: (t >= a) & (t < b)           # noqa: E731
    ts1 = sp_t[1]
    k = win(ts1 - STEADY_LEN, ts1)
    m['ss_x_rms_mm'] = 1e3 * rms(e[k, 0])
    m['ss_y_rms_mm'] = 1e3 * rms(e[k, 1])
    m['ss_yaw_rms_deg'] = math.degrees(rms(e[k, 2]))
    k = win(t0, ts1)
    m['bs_x_peak_mm'] = 1e3 * signed_peak(e[k, 0])
    m['bs_y_peak_mm'] = 1e3 * signed_peak(e[k, 1])
    m['bs_x_settle_s'] = settle(t[k], sm(e[k, 0]), BAND_BELT_X, t0)
    ts = sp_t[1:]
    for s in range(min(4, len(ts))):
        name = STEP_NAMES[s]
        ax = 0 if s < 2 else 1
        oth = 1 - ax
        d = sp[s + 1, ax] - sp[s, ax]
        k = win(ts[s], ts[s] + STEP_WIN)
        ea = e[k, ax]
        ef = sm(ea)
        m[f'{name}_overshoot_pct'] = 100 * max(0.0, float(np.max(np.sign(d) * ef))) / abs(d)
        m[f'{name}_settle_s'] = settle(t[k], ef, BAND_STEP[ax], ts[s])
        kss = win(ts[s] + STEP_SS[0], ts[s] + STEP_SS[1])
        m[f'{name}_sserr_mm'] = 1e3 * float(np.mean(e[kss, ax]))
        rf = sm((ea + d) / d)
        tr = t[k]
        i10 = np.nonzero(rf >= 0.1)[0]
        i90 = np.nonzero(rf >= 0.9)[0]
        m[f'{name}_rise_s'] = float(tr[i90[0]] - tr[i10[0]]) if len(i10) and len(i90) else math.nan
        m[f'{name}_cross_mm'] = 1e3 * float(np.max(np.abs(e[k, oth])))
    t_stop = float(D['t_stop'])
    k = win(t_stop, t_stop + AFTER_STOP)
    m['stop_x_peak_mm'] = 1e3 * signed_peak(e[k, 0])
    dbg_t = np.asarray(D['dbg_t'], float)
    kd = (dbg_t >= sp_t[0]) & (dbg_t < t_stop)
    m['sat_v_pct'] = 100 * float(np.mean(np.asarray(D['sat_v'], float)[kd]))
    m['sat_w_pct'] = 100 * float(np.mean(np.asarray(D['sat_w'], float)[kd]))
    cmd_t, v, w = np.asarray(D['cmd_t'], float), np.asarray(D['v'], float), np.asarray(D['w'], float)
    kc = np.nonzero((cmd_t >= sp_t[0]) & (cmd_t < t_stop))[0]
    dv = np.abs(np.diff(v[kc]))
    dtc = np.diff(cmd_t[kc])
    m['sat_a_pct'] = 100 * float(np.mean((dv >= D['a_max'] * dtc - 1e-6) & (dv > 1e-6)))
    ke = (cmd_t >= t0) & (cmd_t < t_stop)
    ff = interp_previous(cmd_t[ke], dbg_t, np.asarray(D['ff'], float))
    m['eff_v_rms_mms'] = 1e3 * rms(v[ke] - ff)
    m['eff_w_rms_mrads'] = 1e3 * rms(w[ke])
    tk = cmd_t[ke]
    T = tk[-1] - tk[0]
    m['tv_v_mms2'] = 1e3 * float(np.sum(np.abs(np.diff(v[ke])))) / T
    m['tv_w_mrads2'] = 1e3 * float(np.sum(np.abs(np.diff(w[ke])))) / T
    # computation time of compute() per cycle (robot / Gazebo bags since 6 Nov; absent in Simulink and in older bags)
    ct = np.asarray(D.get('compute_t', []), float)
    cu = np.asarray(D.get('compute_us', []), float)
    kk = (ct >= sp_t[0]) & (ct < t_stop) & (cu > 0) if len(ct) else np.zeros(0, bool)
    if kk.any():
        m['compute_median_us'] = float(np.median(cu[kk]))
        m['compute_p99_us'] = float(np.percentile(cu[kk], 99))
        m['compute_max_us'] = float(np.max(cu[kk]))
    else:
        m['compute_median_us'] = m['compute_p99_us'] = m['compute_max_us'] = math.nan
    return m


# ----------------------------------------------------------------------------------------------------------------------------
def read_sim_csv(d):
    """A run exported by comparison_20261106('export'): returns (D, MATLAB metrics)."""
    ld = lambda f: np.atleast_2d(np.loadtxt(os.path.join(d, f), delimiter=','))   # noqa: E731
    pose, est, cmd, dbg, sp, sc = (ld(f) for f in ('pose.csv', 'est.csv', 'cmd.csv', 'dbg.csv', 'sp.csv', 'scalars.csv'))
    D = dict(pose_t=pose[:, 0], pose=pose[:, 1:4], est_t=est[:, 0], vb_hat=est[:, 1], cmd_t=cmd[:, 0], v=cmd[:, 1], w=cmd[:, 2],
             dbg_t=dbg[:, 0], ff=dbg[:, 1], sat_v=dbg[:, 2], sat_w=dbg[:, 3], sp_t=sp[:, 0], sp=sp[:, 1:4],
             t_stop=sc[0, 0], a_max=sc[0, 1])
    ref = {}
    with open(os.path.join(d, 'metrics.csv')) as f:
        for row in csv.reader(f):
            ref[row[0]] = float(row[1]) if row[1] not in ('NaN', '') else math.nan
    return D, ref


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(path, a_max):
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    from erdem_treadmill_tools.bag_compat import deserialize
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {tt.name: tt.type for tt in r.get_all_topics_and_types()}
    ns_cmd = [n for n, ty in types.items() if n.endswith('/cmd_vel') and n.count('/') == 2 and not n.startswith('/treadmill')
              and ty == 'geometry_msgs/msg/TwistStamped']
    if len(ns_cmd) != 1:
        raise ValueError(f'cannot find the supervisor output /<ns>/cmd_vel among {sorted(types)}')
    want = {'/treadmill/lidar_pose', '/treadmill/estimate', '/treadmill/control_debug', '/treadmill/protocol_event',
            '/treadmill/oracle_estimate', ns_cmd[0]}
    missing = {'/treadmill/lidar_pose', '/treadmill/estimate', '/treadmill/control_debug', '/treadmill/protocol_event'} - set(types)
    if missing:
        raise ValueError(f'bag lacks {sorted(missing)}')
    r.set_filter(rosbag2_py.StorageFilter(topics=sorted(want & set(types))))
    pose, est, cmd, dbg, ev, gt = [], [], [], [], [], []
    while r.has_next():
        topic, data, tns = r.read_next()
        t = tns * 1e-9
        msg = deserialize(data, get_message(types[topic]), types[topic])
        if topic == '/treadmill/lidar_pose':
            pose.append((t, msg.x, msg.y, msg.yaw))
        elif topic == '/treadmill/estimate':
            est.append((t, msg.belt_speed))
        elif topic == '/treadmill/oracle_estimate':
            gt.append((t, msg.x, msg.y, msg.yaw))
        elif topic == '/treadmill/control_debug':
            dbg.append((t, msg.ff, float(msg.sat_v), float(msg.sat_w), msg.compute_us, msg.mode))
        elif topic == '/treadmill/protocol_event':
            ev.append((t, msg.data.split(',')))
        else:
            cmd.append((t, msg.twist.linear.x, msg.twist.angular.z))
    # engage time: the first engaged control cycle (control_debug is recorded live); the 'engaged' event is latched and may be
    # replayed to a late recorder with a later receive time.  Nominal setpoint: from the start / engaged / step_x_back event.
    first_step = min([t for t, f in ev if f[0] in STEP_EVENTS], default=None)
    t_eng = next((d_[0] for d_ in dbg if d_[5] not in ('disengaged', '') and (first_step is None or d_[0] < first_step)), None)
    sp0 = next((tuple(float(v) for v in f[1:4]) for _, f in ev if f[0] in ('engaged', 'start', 'step_x_back')), None)
    sp_rows, t_stop, info = [], None, {}
    if t_eng is not None and sp0 is not None:
        sp_rows.append((t_eng,) + sp0)
    for t, f in ev:
        name = f[0]
        if name in STEP_EVENTS:
            sp_rows.append((t, float(f[1]), float(f[2]), float(f[3])))
        elif name == 'stop':
            t_stop = t
        elif name == 'start':
            info['start'] = ','.join(f[4:])
        elif name == 'abort':
            info['abort'] = ','.join(f[4:])
    if 'abort' in info:
        raise ValueError(f'run aborted ({info["abort"]}): it does not count')
    if t_stop is None or len(sp_rows) < 5:
        raise ValueError(f'protocol events incomplete: {[f[0] for _, f in ev]}')
    comp = np.array([(d_[0], d_[4]) for d_ in dbg if d_[5] in ('run', 'low_speed')], float).reshape(-1, 2)
    dbg = [d_[:4] for d_ in dbg]
    P, E, C, G = (np.array(x, float) for x in (pose, est, cmd, dbg))
    S = np.array(sp_rows, float)
    D = dict(pose_t=P[:, 0], pose=P[:, 1:4], est_t=E[:, 0], vb_hat=E[:, 1], cmd_t=C[:, 0], v=C[:, 1], w=C[:, 2],
             dbg_t=G[:, 0], ff=G[:, 1], sat_v=G[:, 2], sat_w=G[:, 3], sp_t=S[:, 0], sp=S[:, 1:4], t_stop=t_stop, a_max=a_max)
    D['compute_t'], D['compute_us'] = comp[:, 0], comp[:, 1]      # cycles in which compute() ran
    if gt:
        Gt = np.array(gt, float)
        # ground truth on the lidar pose times (as sk_protocol_data.m does for Simulink)
        D['true_pose'] = np.column_stack([np.interp(D['pose_t'], Gt[:, 0], Gt[:, j]) for j in (1, 2, 3)])
    info['ns'] = ns_cmd[0]
    return D, info


def fmt(v, key=''):
    if isinstance(v, float) and math.isnan(v):
        return 'n/a' if key.startswith('compute_') else 'n/s'
    return f'{v:.3g}'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('paths', nargs='+')
    ap.add_argument('--sim-csv', action='store_true', help='paths are Simulink export folders: compare with the MATLAB metrics')
    ap.add_argument('--a-max', type=float, default=0.5, help='supervisor limits.a_max of the run [m/s^2] (robot 0.5)')
    ap.add_argument('--json', action='store_true', help='print JSON instead of the table')
    a = ap.parse_args()
    if a.sim_csv:
        worst = 0.0
        for p in a.paths:
            D, ref = read_sim_csv(p)
            m = metrics(D)
            for k, v in m.items():
                if k.startswith('compute_'):
                    continue                       # not measured in Simulink (MATLAB: timing stage, MEX)
                r = ref.get(k, math.nan)
                if math.isnan(v) != math.isnan(r):
                    print(f'MISMATCH {os.path.basename(p)} {k}: python {v} matlab {r}')
                    worst = math.inf
                elif not math.isnan(v):
                    worst = max(worst, abs(v - r) / max(1.0, abs(r)))
        print(f'parity: {len(a.paths)} runs, largest difference python - matlab {worst:.3g} (relative, abs below 1)')
        return 0 if worst < 1e-9 else 1
    rc = 0
    for p in a.paths:
        p = p.rstrip('/')
        try:
            D, info = read_bag(p, a.a_max)
            m = metrics(D)
            out = {'bag': p, 'info': info, 'metrics': m}
            if 'true_pose' in D:
                Dt = dict(D, pose=D['true_pose'])
                out['metrics_true_pose'] = metrics(Dt)
        except ValueError as e:
            print(f'{p}: {e}')
            rc = 2
            continue
        with open(p + '.protocol_metrics.json', 'w') as f:
            json.dump(out, f, indent=1, default=lambda x: None)
        if a.json:
            print(json.dumps(out, indent=1))
            continue
        print(f'\n{os.path.basename(p)}  ({info.get("start", "")}, output {info["ns"]})')
        tp = out.get('metrics_true_pose')
        print(f'  {"metric":42s} {"lidar pose":>11s}' + (f' {"true pose":>10s}' if tp else ''))
        for k, label in TABLE:
            print(f'  {label:42s} {fmt(m[k], k):>11s}' + (f' {fmt(tp[k], k):>10s}' if tp else ''))
    return rc


if __name__ == '__main__':
    sys.exit(main())
