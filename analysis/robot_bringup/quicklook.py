#!/usr/bin/env python3
"""Quick look at one run bag, on the robot right after the run (numpy + rosbag2 only, no plots; read-only).

  python3 ~/erdem_jackal_ws/analysis/robot_bringup/quicklook.py <bag dir or run_<time>_<label>> [--steady A B] [--sp 0.03]

Prints: bag counts; engaged window, belt start / stop (FTMS /treadmill/state if recorded, else the belt-speed estimate, labelled);
estimate x / y / yaw RMS and peak (steady window: belt start + 15 s .. belt stop - 3 s, or the engaged window if the belt never ran);
belt-start x peak (first 15 s after the start); belt-speed estimate mean / std against FTMS; controller mode switches; v / w
saturation %; supervisor states and events; localizer latency_ms (definition A) p95 and count > 50 ms; invalid poses, rejects;
lateral bursts (lidar |y| > 6 mm or |yaw| > 0.6 deg, merged when < 3 s apart, as analysis/lab_20261103/rep2_bursts.py) and the
largest y / yaw spectral line 0.02-2 Hz in the steady window; the lab abort check for the controller that ran (ABORT_X_MM).
Also (9 Nov): the battery voltage at the start and end of the run (/<ns>/platform/bms/state, recorded by run_recorder; recording
only); the profile of the run from its label ('base' in the label = profile baseline, else tuned) and its normal limits checked on
the commands (|v_cmd|, |dv/dt|; bags before 10 Nov = baseline, --profile overrides); WATCH items: steady v_cmd std, wheel vs lidar
speed (slip: wheel speed - (lidar dx/dt + belt speed): OAK-D tag speed with --belt-speed, else FTMS as a ROUGH indicator), x error against the IMU forward acceleration (levelling); a final SUMMARY line per run.
Also (10 Nov, timing fix): message age per topic = bag receive time - header stamp (the recorder runs on the robot, so both are
the robot clock), median / p95 / min / max, checked against EXPECTED_AGE (medians of the 26 Oct - 2 Nov robot bags); a stamp
ahead of its receive time, or the lidar cloud outside 95-130 ms, is a clock problem (e.g. PTP / UTC-TAI 37 s).  The headers are
read from the raw bytes (no deserialization), the cloud included (only its header; --no-cloud-age skips the cloud).  WATCH
timing: the largest x line of the lidar pose at 1.2-2.2 Hz in the steady window (the 1.67 Hz cycle of 28 Oct came from an
uncompensated effective lag between wheel-derived and lidar-derived motion, 0.19 s on the belt, not a confirmed clock offset;
the EKF's lidar_time_offset 0.19 compensates it and the line must stay small).
Also (13 Nov): dominant y / yaw burst frequency (0.05-1 Hz peak of the lidar pose, steady window) with the belt speed and f / v
(cycles per metre of belt, and per belt revolution with --loop-length) to test whether the burst scales with belt speed; for
random-speed runs ('rand' in the label, speed changes found in FTMS /treadmill/state) the x error RMS / peak and the command std over
the whole speed-change window and the x peak after each change; for box runs ('box' in the label) per drop the peak x / y / yaw of
the lidar pose, the recovery time to within 5 mm and whether a barrier fired (drop times: IMU impacts, or --drops t1,t2,... [s from
the bag start]; the OAK-D version is analysis/disturbance/box_drops.py on the PC).
The clouds are not deserialized.  Times are seconds from the bag start.
"""
import argparse
import collections
import os
import re
import re as _re
import sys

import numpy as np
import rosbag2_py
from erdem_treadmill_tools.bag_compat import deserialize   # ControlDebug of bags before 6 Nov (compute_us)
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'disturbance'))
import drops as _drops   # noqa: E402  (per-drop metrics, shared with box_drops.py)

NS = '/j100_0948'
SKIP = {f'{NS}/sensors/lidar3d_0/points', '/treadmill/reference_cloud', f'{NS}/tf', f'{NS}/tf_static'}
BELT_ON = 0.05          # [m/s] belt counts as running above this
BURST_Y, BURST_YAW, BURST_GAP = 6.0, 0.6, 3.0     # mm, deg, s
# Lab x abort, |estimate x - nominal x0| while engaged (docs/LAB_NEXT_PROTOCOL.md).  10 cm (BRINGUP) for PID and SMC.  ADRC 15 cm,
# decided 9 Nov 2026: at the common Ms its belt-start / STOP excursion is ~11 cm in sim (-112 mm model, -138 mm at the slowest
# sysid fit); 15 cm still leaves > 0.26 m from the footprint to the hood and the rear belt end.  ADRC at 1.0 km/h only.
ABORT_X_MM = {'adrc': 150.0}
ABORT_X_DEFAULT_MM = 100.0
ABORT_Y_MM = 20.0       # in practice the supervisor warning (BRINGUP)
ADRC_MAX_BELT = 0.35    # [m/s] above this the belt was not at 1.0 km/h (0.278 m/s); 1.5 km/h = 0.417 m/s
# Parameter profiles (erdem_treadmill_control config/profiles): normal-operation limits [m/s], [m/s^2].  The run label carries the
# profile: 'base' in the label (e.g. proto_pidbase_10_r1) = baseline (robot PID until 9 Nov), else tuned.
PROFILE_LIMITS = {'tuned': (1.0, 1.9), 'baseline': (0.7, 0.5)}
BATTERY_MIN_V = 25.3    # [V] lab rule (~50 %, bags 26 Oct - 2 Nov: 58-65 % = 25.9-26.5 V, 20 % = 22.7 V); read standing still
WHEEL_R = 0.098         # [m] platform wheel radius (diff_4wd.yaml)


# message age = receive - stamp [s]: (median low, median high, max) per topic suffix; robot bags 26 Oct - 2 Nov:
# cloud 0.102-0.105 (header = first packet of the 100 ms frame, receive-time mode), joint_states 0.0001, imu_0 0.015 (p95 0.030;
# stamped before a batched publish), bms 0.0005, cmd 0.0002, lidar_pose 0.156 (p95 0.187), estimate 0.0001
EXPECTED_AGE = {'sensors/lidar3d_0/points': (0.095, 0.130, 0.25), 'platform/joint_states': (0.0, 0.005, 0.05),
                'sensors/imu_0/data': (0.005, 0.035, 0.08), 'platform/bms/state': (0.0, 0.005, 0.05),
                'platform/cmd_vel': (0.0, 0.005, 0.05), '/treadmill/lidar_pose': (0.08, 0.25, 0.6),
                '/treadmill/estimate': (0.0, 0.005, 0.05)}
# stamped on the lab PC (FTMS bridge), not on the robot: its age is the PC - robot clock offset plus transport (information only)
AGE_OTHER_CLOCK = {'/treadmill/state'}
TIMING_LINE_MM = 5.0    # [mm] WATCH timing: x line 1.2-2.2 Hz; calibration: G2 28 Oct 100-124 s (1.67 Hz cycle) 9.4 mm,
                        # G2c 28 Oct 0.9 mm, G2c rep2 2 Nov 0.7 mm


def message_ages(path, with_cloud=True):
    """{topic: array of receive - stamp [s]} for every topic whose message starts with std_msgs/Header, from the raw CDR bytes
    (header.stamp = int32 sec, uint32 nanosec after the 4-byte encapsulation): no deserialization, so the cloud costs only I/O."""
    import struct
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    want = []
    for tm in r.get_all_topics_and_types():
        try:
            fields = list(get_message(tm.type).get_fields_and_field_types())
        except Exception:
            continue
        if fields and fields[0] == 'header' and (with_cloud or not tm.name.endswith('lidar3d_0/points')):
            want.append(tm.name)
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    out = collections.defaultdict(list)
    while r.has_next():
        topic, data, t = r.read_next()
        sec, nsec = struct.unpack_from('<iI', data, 4)
        out[topic].append(t * 1e-9 - (sec + nsec * 1e-9))
    return {k: np.array(v) for k, v in out.items()}


PROFILES_SINCE = '20261110'     # first lab day with the parameter profiles; earlier bags ran the robot PID with the old limits


def profile_of(name, override=None):
    """(profile, how it was decided) of a run bag: --profile, else bags before PROFILES_SINCE = baseline (pre-profile), else the
    label ('base' in it = baseline, otherwise tuned)."""
    if override:
        return override, '--profile'
    m = re.search(r'(20\d{6})_\d{6}', name)
    if m and m.group(1) < PROFILES_SINCE:
        return 'baseline', f'pre-profile bag ({m.group(1)})'
    return ('baseline', 'label') if 'base' in name else ('tuned', 'label')


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in types if t not in SKIP]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    out = collections.defaultdict(list)
    while r.has_next():
        topic, data, t = r.read_next()
        out[topic].append((t * 1e-9, deserialize(data, get_message(types[topic]), types[topic])))
    info = rosbag2_py.Info().read_metadata(path, 'mcap')
    counts = {tm.topic_metadata.name: tm.message_count for tm in info.topics_with_message_count}
    return out, counts, info.starting_time.nanoseconds * 1e-9, info.duration.nanoseconds * 1e-9


def periodogram(t, x):
    dt = np.median(np.diff(t))
    tu = np.arange(t[0], t[-1], dt)
    u = np.interp(tu, t, x)
    u = u - np.polyval(np.polyfit(tu, u, 1), tu)
    w = np.hanning(len(u))
    return np.fft.rfftfreq(len(u), dt), 2 * np.abs(np.fft.rfft(u * w)) / w.sum()


def line(t, x, lo=0.02, hi=2.0):
    if len(t) < 50 or t[-1] - t[0] < 2 / lo:
        lo = 2 / max(t[-1] - t[0], 1e-3)
    f, a = periodogram(t, x)
    k = (f >= lo) & (f <= hi)
    if not k.any():
        return 'n/a'
    i = np.argmax(a[k])
    return f'{f[k][i]:.3f} Hz ({a[k][i]:.2f})'


def line_num(t, x, lo=0.05, hi=1.0):
    """(f [Hz], amplitude, amplitude / median amplitude in the band) of the largest line, or None."""
    if len(t) < 50 or t[-1] - t[0] < 2 / lo:
        return None
    f, a = periodogram(t, x)
    k = (f >= lo) & (f <= hi)
    if not k.any():
        return None
    i = int(np.argmax(a[k]))
    return float(f[k][i]), float(a[k][i]), float(a[k][i] / max(np.median(a[k]), 1e-12))


def speed_changes(t, target, min_step=0.02, group=3.0):
    """Hand speed changes of the console from the FTMS speed_target [m/s]: after the first level above BELT_ON, changes of more than
    min_step, merged when less than `group` s apart. [(t_start, t_end, v_from, v_to)]; the change to a stop (< BELT_ON) is left out."""
    t = np.asarray(t); v = np.asarray(target)
    on = np.where(v > BELT_ON)[0]
    if not len(on):
        return []
    out = []
    for i in range(on[0] + 1, len(v)):
        if abs(v[i] - v[i - 1]) > min_step:
            if out and t[i] - out[-1][1] < group:
                out[-1][1], out[-1][3] = t[i], v[i]
            else:
                out.append([t[i], t[i], v[i - 1], v[i]])
    return [tuple(c) for c in out if c[3] > BELT_ON]


def rms(x):
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float('nan')


def pk(x):
    return float(x[np.argmax(np.abs(x))]) if len(x) else float('nan')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--steady', nargs=2, type=float, metavar=('A', 'B'), help='steady window [s from bag start], overrides the automatic one')
    ap.add_argument('--sp', type=float, default=0.03, help='setpoint x [m] (control.yaml)')
    ap.add_argument('--profile', choices=['tuned', 'baseline'], default=None,
                    help='override the profile read from the label / bag date')
    ap.add_argument('--belt-speed', default=None, help='belt speed ground truth for the slip check: tag_speed.csv of '
                    'belt_video (OAK-D, column t_bag_s aligned to the bag); replaces the FTMS rough indicator')
    ap.add_argument('--loop-length', type=float, default=None, help='belt loop length [m] (belt_loop.py): burst cycles per revolution')
    ap.add_argument('--drops', default=None, help='box runs: drop (impact) times [s from the bag start], comma list; default from the IMU')
    ap.add_argument('--no-cloud-age', action='store_true', help='message ages without the raw cloud (saves reading it)')
    a = ap.parse_args()
    path = a.bag if os.path.isdir(a.bag) else os.path.expanduser(os.path.join('~/erdem_jackal_data/bags', a.bag))
    path = path.rstrip('/')
    if not os.path.isfile(os.path.join(path, 'metadata.yaml')):
        sys.exit(f'no metadata.yaml in {path}: recorder not stopped cleanly?')
    d, cnt, t0, dur = read(path)
    T = lambda topic: np.array([t - t0 for t, _ in d[topic]])
    print(f'== {os.path.basename(path)}: {dur:.1f} s')
    keys = [f'{NS}/sensors/lidar3d_0/points', f'{NS}/sensors/imu_0/data', f'{NS}/tf_static', '/treadmill/lidar_pose', '/treadmill/estimate',
            '/treadmill/control_debug', '/treadmill/state', '/treadmill/supervisor_event', '/treadmill/lidar_rejects',
            '/treadmill/cmd_vel_raw', f'{NS}/cmd_vel', f'{NS}/platform/cmd_vel', f'{NS}/platform/emergency_stop', f'{NS}/rc_teleop/cmd_vel',
            f'{NS}/platform/safety_stop']
    print(' counts: ' + ', '.join(f'{k.replace(NS + "/", "")} {cnt.get(k, "absent")}' for k in keys))
    profile, why = profile_of(os.path.basename(path), a.profile)
    bms = d[f'{NS}/platform/bms/state']
    if bms:
        pc = lambda m: 100 * (m.percentage if m.percentage <= 1.0 else m.percentage / 100.0)
        v_bat = (bms[0][1].voltage, bms[-1][1].voltage)
        print(f' battery: start {v_bat[0]:.2f} V ({pc(bms[0][1]):.0f} %), end {v_bat[1]:.2f} V ({pc(bms[-1][1]):.0f} %)'
              + ('' if v_bat[0] >= BATTERY_MIN_V else f'  BELOW {BATTERY_MIN_V} V AT THE START: lab rule'))
    else:
        v_bat = (float('nan'), float('nan'))
        print(' battery: no platform/bms/state in the bag')

    # engaged window, modes, saturation
    db = d['/treadmill/control_debug']
    td = T('/treadmill/control_debug')
    mode = np.array([m.mode for _, m in db])
    eng = mode != 'disengaged'
    if eng.any():
        e0, e1 = td[eng][0], td[eng][-1]
        ctl = collections.Counter(np.array([m.controller for _, m in db])[eng])
        ctrl = ctl.most_common(1)[0][0]
        print(f' engaged {e0:.1f}-{e1:.1f} s ({eng.sum()} cycles); controller {dict(ctl)}; modes while engaged {dict(collections.Counter(mode[eng]))}')
        sw = [(round(td[i], 1), mode[i - 1], mode[i]) for i in range(1, len(mode)) if mode[i] != mode[i - 1]]
        print(f' mode switches {len(sw)}: ' + '; '.join(f'{t} {p}->{q}' for t, p, q in sw[:12]) + (' ...' if len(sw) > 12 else ''))
        sv = np.array([m.sat_v for _, m in db])[eng]; sw_ = np.array([m.sat_w for _, m in db])[eng]
        fr = np.array([m.freeze for _, m in db])[eng]; re = np.array([m.reentry for _, m in db])[eng]
        print(f' saturation while engaged: v {100 * sv.mean():.1f} %, w {100 * sw_.mean():.1f} %; freeze {100 * fr.mean():.1f} %, re-entry {100 * re.mean():.1f} %; '
              f'jump_count {db[-1][1].jump_count}')
        cu = np.array([m.compute_us for _, m in db])[eng]
        cu = cu[cu > 0]
        print(f' compute() per cycle: median {np.median(cu):.1f}, p99 {np.percentile(cu, 99):.1f}, max {cu.max():.1f} us ({len(cu)} cycles)'
              if len(cu) else ' compute() per cycle: not recorded (bag before 6 Nov 2026)')
    else:
        e0 = e1 = None
        ctl, ctrl = collections.Counter(), None
        print(' never engaged')

    # belt start / stop
    src = None
    if d['/treadmill/state']:
        tf = T('/treadmill/state'); vs = np.array([m.speed for _, m in d['/treadmill/state']])
        on = vs > BELT_ON; src = 'FTMS'
    est = d['/treadmill/estimate']
    te = T('/treadmill/estimate')
    vb = np.array([m.belt_speed for _, m in est]) if est else np.array([])
    if src is None and len(vb):
        tf, vs = te, np.convolve(vb, np.ones(25) / 25, 'same'); on = vs > 0.1; src = 'belt-speed estimate, 0.5 s avg > 0.1 m/s'
    if src and on.any():
        b0, b1 = tf[on][0], tf[on][-1]
        print(f' belt {b0:.1f}-{b1:.1f} s ({src}); FTMS speeds {sorted(set(np.round(vs[on], 3)))[:6] if src == "FTMS" else "-"}')
    else:
        b0 = b1 = None
        print(f' belt not running ({src or "no FTMS, no estimate"})')
    if a.steady:
        A, B = a.steady
    elif b0 is not None and b1 - b0 > 20:
        A, B = b0 + 15, b1 - 3
    elif e0 is not None:
        A, B = e0 + 2, e1
    else:
        A, B = te[0] if len(te) else 0, te[-1] if len(te) else dur
    print(f' steady window {A:.1f}-{B:.1f} s ({B - A:.0f} s)')

    # estimate errors
    if est:
        x = 1e3 * (np.array([m.x for _, m in est]) - a.sp); y = 1e3 * np.array([m.y for _, m in est]); yaw = np.degrees([m.yaw for _, m in est])
        val = np.array([m.valid for _, m in est])
        k = (te >= A) & (te <= B)
        print(f' estimate, steady: x RMS {rms(x[k]):.2f} peak {pk(x[k]):+.1f} mm | y RMS {rms(y[k]):.2f} peak {pk(y[k]):+.1f} mm | '
              f'yaw RMS {rms(yaw[k]):.3f} peak {pk(yaw[k]):+.2f} deg | invalid {int((~val[k]).sum())}')
        if e0 is not None:
            ke = (te >= e0) & (te <= e1)
            print(f' estimate, whole engaged: x RMS {rms(x[ke]):.2f} peak {pk(x[ke]):+.1f} | y RMS {rms(y[ke]):.2f} peak {pk(y[ke]):+.1f} mm | yaw peak {pk(yaw[ke]):+.2f} deg')
        if b0 is not None:
            ks = (te >= b0) & (te <= b0 + 15)
            peak_bs = pk(x[ks])
            print(f' belt-start x peak (first 15 s) {pk(x[ks]):+.1f} mm at {te[ks][np.argmax(np.abs(x[ks]))]:.1f} s; belt-stop x peak (to +10 s) '
                  f'{pk(x[(te >= b1) & (te <= b1 + 10)]):+.1f} mm')
            msg = f' belt-speed estimate, steady: mean {1e3 * vb[k].mean():.1f} std {1e3 * vb[k].std():.1f} mm/s'
            if src == 'FTMS':
                kf = (tf >= A) & (tf <= B)
                msg += f'; FTMS mean {1e3 * vs[kf].mean():.1f} mm/s (FTMS reads up to 11 % low)' if kf.any() else ''
            print(msg)

    # lab abort check, per controller (x / y from the nominal x0, as the console shows them)
    if est and e0 is not None:
        ax = ABORT_X_MM.get(ctrl, ABORT_X_DEFAULT_MM)
        ke = (te >= e0) & (te <= e1)
        bad = []
        if len(ctl) > 1:
            bad.append(f'controller changed while engaged {dict(ctl)}')
        ix, iy = np.argmax(np.abs(x[ke])), np.argmax(np.abs(y[ke]))
        if abs(x[ke][ix]) > ax:
            bad.append(f'|x| {abs(x[ke][ix]):.0f} mm > {ax:.0f} at {te[ke][ix]:.1f} s')
        if abs(y[ke][iy]) > ABORT_Y_MM:
            bad.append(f'|y| {abs(y[ke][iy]):.0f} mm > {ABORT_Y_MM:.0f} at {te[ke][iy]:.1f} s')
        if ctrl == 'adrc' and b0 is not None:
            kb = (te >= A) & (te <= B)
            vbm = vb[kb].mean() if kb.any() else vb.max()
            if vbm > ADRC_MAX_BELT:
                bad.append(f'ADRC with the belt at {3.6 * vbm:.2f} km/h: ADRC runs at 1.0 km/h only')
        print(f' ABORT CHECK ({ctrl}: |x| <= {ax:.0f} mm, |y| <= {ABORT_Y_MM:.0f} mm, engaged): '
              + ('ok, peaks ' + f'x {x[ke][ix]:+.0f} / y {y[ke][iy]:+.0f} mm' if not bad else 'EXCEEDED: ' + '; '.join(bad)))

    # profile limits on the commands, WATCH items
    summ = {'peak': float('nan'), 'std': float('nan'), 'slip': float('nan'), 'lev': float('nan')}
    if d[f'{NS}/cmd_vel'] and e0 is not None:
        tc = T(f'{NS}/cmd_vel'); vc = np.array([m.twist.linear.x for _, m in d[f'{NS}/cmd_vel']])
        kc = (tc >= e0) & (tc <= e1)
        vmax, amax = PROFILE_LIMITS[profile]
        acc = np.abs(np.diff(vc[kc])) / np.maximum(np.diff(tc[kc]), 1e-3) if kc.sum() > 2 else np.array([0.0])
        print(f' profile {profile} ({why}): |v_cmd| max {np.abs(vc[kc]).max():.3f} m/s (limit {vmax}), |dv/dt| p99 '
              f'{np.percentile(acc, 99):.2f} m/s^2 (limit {amax})' + ('  ABOVE THE PROFILE LIMIT' if np.abs(vc[kc]).max() > vmax + 1e-3 else ''))
        ks = (tc >= A) & (tc <= B)
        if ks.sum() > 50:
            summ['std'] = 1e3 * vc[ks].std()
            print(f' WATCH command: steady v_cmd std {summ["std"]:.1f} mm/s (sim, tuned PID, realistic noise ~7.6; robot PID ~5.6)')
    js = d[f'{NS}/platform/joint_states']; lp_ = d['/treadmill/lidar_pose']
    gt = None
    if a.belt_speed:                                   # OAK-D tag speed (belt_video), bag time base
        import csv as _csv
        rows = [r_ for r_ in _csv.DictReader(open(a.belt_speed)) if r_.get('t_bag_s')]
        if rows:
            gt = (np.array([float(r_['t_bag_s']) for r_ in rows]) - t0, np.array([float(r_['speed_m_s']) for r_ in rows]), 'OAK-D tag speed')
    if gt is None and src == 'FTMS':
        gt = (tf, vs, 'FTMS (ROUGH: setpoint, up to 11 % low, lags)')
    if js and lp_ and gt is not None and b0 is not None:
        tg_src, vg_src, gname = gt
        tj = T(f'{NS}/platform/joint_states'); vw = WHEEL_R * np.array([np.mean(m.velocity) if len(m.velocity) else np.nan for _, m in js])
        tl_ = T('/treadmill/lidar_pose'); lx = np.array([m.x for _, m in lp_])
        tg = np.arange(max(tl_[0], tj[0], tg_src[0]), min(tl_[-1], tj[-1], tg_src[-1]), 0.1)
        if len(tg) > 20:
            lxs = np.interp(tg, tl_, lx); dx = np.gradient(np.convolve(lxs, np.ones(5) / 5, 'same'), tg)
            res = np.interp(tg, tj, vw) - (dx + np.interp(tg, tg_src, vg_src))
            kss = (tg >= A) & (tg <= B)
            summ['slip'] = 1e3 * np.nanstd(res[kss])
            rough = gname.startswith('FTMS')
            print(f' WATCH slip{" (ROUGH INDICATOR)" if rough else ""}: wheel - (lidar dx/dt + belt from {gname}), steady window: '
                  f'mean {1e3 * np.nanmean(res[kss]):+.0f} mm/s, std {summ["slip"]:.0f} mm/s'
                  + (' - a constant offset is the FTMS scale; the belt start is not checked with FTMS (it lags); use the OAK-D '
                     'belt speed (--belt-speed) when recorded' if rough else ''))
            if not rough:
                kb_ = (tg >= b0) & (tg <= b0 + 15)
                if kb_.any():
                    print(f'   belt start (OAK-D): |residual| max {1e3 * np.nanmax(np.abs(res[kb_])):.0f} mm/s')
    else:
        print(' WATCH slip: needs a belt-speed reference (OAK-D tag_speed.csv via --belt-speed, or FTMS /treadmill/state) with the belt running')
    imu = d[f'{NS}/sensors/imu_0/data']
    if imu and est and b0 is not None and e0 is not None:
        ti = T(f'{NS}/sensors/imu_0/data'); ai = np.array([m.linear_acceleration.x for _, m in imu])
        kk = (te >= max(b0, e0)) & (te <= min(b1, e1))
        if kk.sum() > 100:
            aa = np.interp(te[kk], ti, np.convolve(ai, np.ones(25) / 25, 'same')); aa = aa - aa.mean()
            xx = x[kk] - x[kk].mean()
            slope = float(np.dot(aa, xx) / max(np.dot(aa, aa), 1e-9)); cc = float(np.corrcoef(aa, xx)[0, 1])
            summ['lev'] = slope
            print(f' WATCH levelling: x error vs IMU forward acceleration (belt running): {slope:+.1f} mm per m/s^2, r {cc:+.2f} '
                  f'(a tilt-like localizer error shows as |r| > 0.5)')

    # supervisor
    if d['/treadmill/supervisor_status']:
        ts = T('/treadmill/supervisor_status'); ss = np.array([m.data.split(',')[0] for _, m in d['/treadmill/supervisor_status']])
        print(f' supervisor states {dict(collections.Counter(ss))}; while engaged '
              f'{dict(collections.Counter(ss[(ts >= e0) & (ts <= e1)])) if e0 is not None else "-"}')
    ev = [(round(t - t0, 1), m.data) for t, m in d['/treadmill/supervisor_event']]
    print(f' supervisor events {len(ev)}: ' + '; '.join(f'{t} {s[:70]}' for t, s in ev[:8]))
    if d[f'{NS}/platform/emergency_stop']:
        es = np.array([m.data for _, m in d[f'{NS}/platform/emergency_stop']]); tes = T(f'{NS}/platform/emergency_stop')
        print(f' robot e-stop true {int(es.sum())} of {len(es)}' + (f', while engaged {int(es[(tes >= e0) & (tes <= e1)].sum())}' if e0 is not None else ''))

    # localizer
    lp = d['/treadmill/lidar_pose']
    if lp:
        tl = T('/treadmill/lidar_pose')
        lat = np.array([m.latency_ms for _, m in lp]); kl = (tl >= A) & (tl <= B)
        lv = np.array([m.valid for _, m in lp])
        print(f' localizer latency_ms p95 all {np.percentile(lat, 95):.1f}, steady {np.percentile(lat[kl], 95) if kl.any() else float("nan"):.1f}, max {lat.max():.1f} '
              f'at {tl[lat.argmax()]:.1f} s; > 50 ms {int((lat > 50).sum())} of {len(lat)}; invalid poses {int((~lv).sum())}; rejects {len(d["/treadmill/lidar_rejects"])}')
        ly = 1e3 * np.array([m.y for _, m in lp]); lyaw = np.degrees([m.yaw for _, m in lp])
        win = (tl >= (b0 if b0 is not None else A)) & (tl <= (b1 if b1 is not None else B))
        if e0 is not None:
            win &= (tl >= e0) & (tl <= e1)
        hit = np.flatnonzero(((np.abs(ly) > BURST_Y) | (np.abs(lyaw) > BURST_YAW)) & win)
        groups = []
        for i in hit:
            if groups and tl[i] - tl[groups[-1][-1]] < BURST_GAP:
                groups[-1].append(i)
            else:
                groups.append([i])
        print(f' lateral bursts (lidar |y| > {BURST_Y:.0f} mm or |yaw| > {BURST_YAW} deg, belt running, engaged): {len(groups)}')
        for g in groups:
            s, e = tl[g[0]], tl[g[-1]]; kk = (tl >= s) & (tl <= e)
            print(f'   {s:.1f}-{e:.1f} s ({e - s:.1f} s): y {pk(ly[kk]):+.1f} mm, yaw {pk(lyaw[kk]):+.2f} deg')
        if kl.sum() > 100:
            lx = 1e3 * (np.array([m.x for _, m in lp]) - a.sp)
            print(f' spectral line, steady (amplitude in mm / deg): y {line(tl[kl], ly[kl])}, yaw {line(tl[kl], lyaw[kl])}, '
                  f'x {line(tl[kl], lx[kl])}')
            fy, fw = line_num(tl[kl], ly[kl]), line_num(tl[kl], lyaw[kl])
            if est and kl.any():
                kb_ = (te >= A) & (te <= B)
                vmean = float(vb[kb_].mean()) if kb_.any() else float('nan')
                vsd = float(vb[kb_].std()) if kb_.any() else float('nan')
                txt = ' '.join(f'{nm} {r[0]:.3f} Hz (amp {r[1]:.2f}, {r[2]:.0f}x median)' for nm, r in (('y', fy), ('yaw', fw)) if r)
                msg = f' BURST FREQUENCY (0.05-1 Hz peak, steady window): {txt or "n/a"}; belt {vmean:.3f} m/s (std {vsd:.3f})'
                if fy and vmean > 0.05:
                    msg += f'; f/v: y {fy[0] / vmean:.3f}' + (f', yaw {fw[0] / vmean:.3f}' if fw else '') + ' cycles per m'
                    if a.loop_length:
                        msg += f' ({fy[0] / vmean * a.loop_length:.3f} y cycles per revolution of {a.loop_length:.3f} m)'
                if len(groups) > 1:
                    gs = np.array([tl[g[0]] for g in groups]); msg += f'; {len(groups)} bursts, median start interval {np.median(np.diff(gs)):.1f} s'
                print(msg)
                summ['fy'], summ['fw'], summ['v'] = (fy[0] if fy else float('nan')), (fw[0] if fw else float('nan')), vmean
            f_, amp_ = periodogram(tl[kl], lx[kl])
            kk_ = (f_ >= 1.2) & (f_ <= 2.2)
            if kk_.any():
                i_ = int(np.argmax(amp_[kk_]))
                summ['tline'] = float(amp_[kk_][i_])
                print(f' WATCH timing: lidar x line 1.2-2.2 Hz, steady: {f_[kk_][i_]:.2f} Hz {amp_[kk_][i_]:.1f} mm'
                      + (f'  ABOVE {TIMING_LINE_MM:.0f} mm: limit cycle (effective lag between wheel-derived and lidar-derived motion not '
                         f'compensated; EKF lidar_time_offset should be 0.19)'
                         if amp_[kk_][i_] > TIMING_LINE_MM else ''))
    # random speed changes by hand (label 'rand'): whole speed-change window
    runlabel = _re.sub(r'^run_\d{8}_\d{6}_', '', os.path.basename(path))
    if 'rand' in runlabel and est and e0 is not None and d['/treadmill/state']:
        tsf = T('/treadmill/state'); tgt = np.array([m.speed_target for _, m in d['/treadmill/state']])
        ch = speed_changes(tsf, tgt)
        if not ch:
            print(' RANDOM SPEED: no speed change found in FTMS speed_target')
        else:
            wa, wb = ch[0][0], min(ch[-1][1] + 10.0, e1, b1 if b1 is not None else e1)
            kw = (te >= wa) & (te <= wb)
            msg = (f' RANDOM SPEED: {len(ch)} changes ({" ".join(f"{3.6 * c[2]:.1f}>{3.6 * c[3]:.1f}" for c in ch)} km/h), window {wa:.1f}-{wb:.1f} s '
                   f'({wb - wa:.0f} s): x error RMS {rms(x[kw]):.2f} mm, peak {pk(x[kw]):+.1f} mm at {te[kw][np.argmax(np.abs(x[kw]))]:.1f} s')
            if d[f'{NS}/cmd_vel']:
                tc_ = T(f'{NS}/cmd_vel'); vc_ = np.array([m.twist.linear.x for _, m in d[f'{NS}/cmd_vel']])
                kc_ = (tc_ >= wa) & (tc_ <= wb)
                if kc_.sum() > 10:
                    msg += f'; v_cmd std {1e3 * vc_[kc_].std():.1f} mm/s (mean {1e3 * vc_[kc_].mean():.0f}, includes the speed steps themselves)'
                    summ['rstd'] = 1e3 * vc_[kc_].std()
            print(msg)
            summ['rrms'], summ['rpk'] = rms(x[kw]), pk(x[kw])
            for c in ch:
                kk = (te >= c[0]) & (te <= c[1] + 10.0)
                print(f'   {c[0]:6.1f} s  {3.6 * c[2]:.1f} -> {3.6 * c[3]:.1f} km/h: x peak {pk(x[kk]):+.1f} mm, y peak {pk(y[kk]):+.1f} mm within 10 s of the end of the change')

    # box runs (label 'box'): per drop
    if 'box' in runlabel and d[f'{NS}/sensors/imu_0/data'] and lp and e0 is not None:
        imu_ = d[f'{NS}/sensors/imu_0/data']
        ti_ = T(f'{NS}/sensors/imu_0/data'); az_ = np.array([m.linear_acceleration.z for _, m in imu_])
        if a.drops:
            ev_t = [float(v) for v in a.drops.split(',')]; how = '--drops'
        else:
            ev_t = [e_[0] for e_ in _drops.imu_events(ti_, az_)]; how = 'IMU impacts (z acceleration, first strong sample)'
            if b0 is not None:                       # not the belt start or the stop
                ev_t = [v for v in ev_t if b0 + 10.0 <= v <= (b1 - 3.0 if b1 is not None else 1e9)]
        evs = [(round(t - t0, 2), m.data) for t, m in d['/treadmill/supervisor_event']]
        bt = [e_[0] for e_ in evs if e_[1].startswith('barrier')]; bn = [e_[1].split(',', 1)[-1] for e_ in evs if e_[1].startswith('barrier')]
        tl_ = T('/treadmill/lidar_pose')
        rows_ = _drops.drop_metrics(tl_, 1e3 * np.array([m.x for _, m in lp]), 1e3 * np.array([m.y for _, m in lp]),
                                    np.degrees([m.yaw for _, m in lp]), ev_t, bt, bn)
        print(f' BOX DROPS ({len(ev_t)} events from {how}; lidar pose relative to its median 5-1 s before; a tilt artefact of up to +-50 mm is '
              f'possible, OAK-D version: box_drops.py): barrier fired in the run: {"YES " + ", ".join(sorted(set(bn))) if bn else "no"}')
        for ln in _drops.format_rows(rows_):
            print(ln)
        summ['drops'] = len(ev_t); summ['barrier'] = 'yes' if bn else 'no'
        summ['rec'] = ','.join('nr' if r_ is None or r_['recovery_s'] is None else f'{r_["recovery_s"]:.1f}' for r_ in rows_)

    # message ages (stamp vs receive)
    ages = message_ages(path, with_cloud=not a.no_cloud_age)
    if ages:
        print(' message age (receive - stamp, robot clock) [ms]: median / p95 / min / max')
        bad_age = []
        for tp in sorted(ages):
            g = ages[tp]
            if len(g) < 3:
                continue
            key = tp.replace(NS + '/', '')
            exp = EXPECTED_AGE.get(key)
            med = float(np.median(g))
            flag = ''
            if key in AGE_OTHER_CLOCK:
                print(f'   {key:34s} {1e3 * med:8.1f} {1e3 * np.percentile(g, 95):8.1f} {1e3 * g.min():8.1f} {1e3 * g.max():8.1f}'
                      '  (stamped on the lab PC: PC - robot clock offset + transport, information)')
                continue
            if g.min() < -0.005:
                flag = '  STAMP AHEAD OF RECEIVE (clock offset)'
            elif exp and not (exp[0] <= med <= exp[1] and g.max() <= exp[2]):
                flag = f'  OUTSIDE {1e3 * exp[0]:.0f}-{1e3 * exp[1]:.0f} ms (max {1e3 * exp[2]:.0f})'
            if flag:
                bad_age.append(key)
            print(f'   {key:34s} {1e3 * med:8.1f} {1e3 * np.percentile(g, 95):8.1f} {1e3 * g.min():8.1f} {1e3 * g.max():8.1f}{flag}')
        summ['age'] = 'ok' if not bad_age else 'CHECK ' + ','.join(bad_age)
        if bad_age:
            print(f' WATCH timing: message age outside the expected range: {", ".join(bad_age)}')
    # one-line run summary (copy into the run table)
    pb = locals().get('peak_bs', float('nan'))
    abort = locals().get('bad', None)
    print(f'SUMMARY {os.path.basename(path)} | ctrl {ctrl} | profile {profile} | battery {v_bat[0]:.2f} -> {v_bat[1]:.2f} V | '
          f'belt-start x peak {pb:+.1f} mm | steady v_cmd std {summ["std"]:.1f} mm/s | slip residual std {summ["slip"]:.0f} mm/s'
          f'{" (rough, FTMS)" if not a.belt_speed else ""} | '
          f'levelling {summ["lev"]:+.1f} mm/(m/s^2) | x line 1.2-2.2 Hz {summ.get("tline", float("nan")):.1f} mm | '
          f'ages {summ.get("age", "n/a")} | burst f y/yaw {summ.get("fy", float("nan")):.3f}/{summ.get("fw", float("nan")):.3f} Hz at belt '
          f'{summ.get("v", float("nan")):.3f} m/s'
          + (f' | rand x RMS {summ["rrms"]:.1f} peak {summ["rpk"]:+.1f} mm, v_cmd std {summ.get("rstd", float("nan")):.1f} mm/s' if 'rrms' in summ else '')
          + (f' | box {summ["drops"]} drops, recovery [s] {summ["rec"]}, barrier {summ["barrier"]}' if 'drops' in summ else '')
          + f' | abort {"ok" if not abort else "EXCEEDED"}')


if __name__ == '__main__':
    main()
