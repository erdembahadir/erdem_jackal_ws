#!/usr/bin/env python3
"""Quick look at one run bag, on the robot right after the run (numpy + rosbag2 only, no plots; read-only).

  python3 ~/erdem_jackal_ws/analysis/robot_bringup/quicklook.py <bag dir or run_<time>_<label>> [--steady A B] [--sp 0.03]

Prints: bag counts; engaged window, belt start / stop (FTMS /treadmill/state if recorded, else the belt-speed estimate, labelled);
estimate x / y / yaw RMS and peak (steady window: belt start + 15 s .. belt stop - 3 s, or the engaged window if the belt never ran);
belt-start x peak (first 15 s after the start); belt-speed estimate mean / std against FTMS; controller mode switches; v / w
saturation %; supervisor states and events; localizer latency_ms (definition A) p95 and count > 50 ms; invalid poses, rejects;
lateral bursts (lidar |y| > 6 mm or |yaw| > 0.6 deg, merged when < 3 s apart, as analysis/lab_20261103/rep2_bursts.py) and the
largest y / yaw spectral line 0.02-2 Hz in the steady window; the lab abort check for the controller that ran (ABORT_X_MM).
The clouds are not read.  Times are seconds from the bag start.
"""
import argparse
import collections
import os
import sys

import numpy as np
import rosbag2_py
from erdem_treadmill_tools.bag_compat import deserialize   # ControlDebug of bags before 6 Nov (compute_us)
from rosidl_runtime_py.utilities import get_message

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


def rms(x):
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float('nan')


def pk(x):
    return float(x[np.argmax(np.abs(x))]) if len(x) else float('nan')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--steady', nargs=2, type=float, metavar=('A', 'B'), help='steady window [s from bag start], overrides the automatic one')
    ap.add_argument('--sp', type=float, default=0.03, help='setpoint x [m] (control.yaml)')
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
            print(f' spectral line, steady (amplitude in mm / deg): y {line(tl[kl], ly[kl])}, yaw {line(tl[kl], lyaw[kl])}, '
                  f'x {line(tl[kl], 1e3 * (np.array([m.x for _, m in lp])[kl] - a.sp))}')


if __name__ == '__main__':
    main()
