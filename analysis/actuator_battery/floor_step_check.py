#!/usr/bin/env python3
"""Floor step test check (lab sheet, before the belt runs): the sysid linear_steps bag recorded on the floor, read-only.

  python3 analysis/actuator_battery/floor_step_check.py <sysid bag dir or name>

1. FOPDT fit of the wheel response (platform/cmd_vel -> mean wheel speed, battery_lag.fit): PASS if
     fit >= 85 %,  0.95 <= K <= 1.05,  tau + T <= 0.25 s (the supervisor barrier's T_d; sysid upper corner 0.225 s).
2. Slip on the floor, per step (|dv| >= 0.04 m/s): the body speed change from the platform IMU's forward acceleration
   (bias removed over the 0.5 s before the step, integrated over 0.4 s) against the wheel speed change over the same
   0.4 s. PASS if the MEDIAN ratio IMU dv / wheel dv over the steps with a peak wheel acceleration >= 0.8 m/s^2 is >= 0.75.
   Coarse: single steps scatter 0.68-1.35 on the 26 Oct floor runs (no slip; pitch and vibration in the accelerometer),
   median 0.82 and 0.90 in the two runs there, so only a clear, systematic loss of traction fails it.
   (Wheel vs lidar speed is not available on the floor: the treadmill localizer works on the belt only. On the belt,
   quicklook's slip line does that check with the OAK-D belt speed.)
Prints the peak wheel acceleration per step and PASS / FAIL. FAIL: stop before the belt runs.
"""
import os
import sys

import numpy as np

_trapz = getattr(np, 'trapezoid', None) or np.trapz   # numpy 2 renamed trapz (removed later); 1.x has only trapz

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from battery_lag import fit  # noqa: E402

import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402

NS = '/j100_0948'
R = 0.098


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [f'{NS}/platform/cmd_vel', f'{NS}/platform/joint_states', f'{NS}/sensors/imu_0/data']
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
    out = {w: [] for w in want}
    while r.has_next():
        tp, data, t = r.read_next()
        m = deserialize_message(data, get_message(types[tp]))
        if tp.endswith('cmd_vel'):
            out[tp].append((t * 1e-9, m.twist.linear.x))
        elif tp.endswith('joint_states'):
            out[tp].append((t * 1e-9, R * float(np.mean(m.velocity)) if len(m.velocity) else np.nan))
        else:
            out[tp].append((t * 1e-9, m.linear_acceleration.x))
    return {k: np.array(v) for k, v in out.items()}


def slope(t, v, win=0.06):
    a = np.full(len(t), np.nan)
    for i in range(len(t)):
        k = np.abs(t - t[i]) <= win / 2
        if k.sum() >= 3:
            a[i] = np.polyfit(t[k], v[k], 1)[0]
    return a


def main(arg):
    p = arg if os.path.isdir(arg) else os.path.expanduser(os.path.join('~/erdem_jackal_data/bags', arg))
    d = read(p)
    c, j, imu = d[f'{NS}/platform/cmd_vel'], d[f'{NS}/platform/joint_states'], d[f'{NS}/sensors/imu_0/data']
    ok = True
    K, tau, T, f = fit(c[:, 0], c[:, 1], j[:, 0], j[:, 1])
    fit_ok = f >= 85 and 0.95 <= K <= 1.05 and tau + T <= 0.25
    ok &= fit_ok
    print(f'FOPDT: K {K:.3f}, tau {tau:.3f} s, T {T:.3f} s (tau + T {tau + T:.3f} <= 0.25), fit {f:.1f} % (>= 85): '
          f'{"PASS" if fit_ok else "FAIL"}')
    a = slope(j[:, 0], j[:, 1])
    jumps = np.flatnonzero(np.abs(np.diff(c[:, 1])) >= 0.04)
    ratios = []
    for k in jumps:
        t1 = c[k + 1, 0]
        kw = (j[:, 0] >= t1) & (j[:, 0] <= t1 + 0.8)
        apk = float(np.nanmax(np.abs(a[kw]))) if kw.any() else float('nan')
        dvw = float(np.interp(t1 + 0.4, j[:, 0], j[:, 1]) - np.interp(t1, j[:, 0], j[:, 1]))
        if len(imu):
            kb = (imu[:, 0] >= t1 - 0.5) & (imu[:, 0] < t1)
            ki = (imu[:, 0] >= t1) & (imu[:, 0] <= t1 + 0.4)
            bias = np.median(imu[kb, 1]) if kb.any() else 0.0
            dvi = float(_trapz(imu[ki, 1] - bias, imu[ki, 0])) if ki.sum() > 2 else float('nan')
        else:
            dvi = float('nan')
        ratio = dvi / dvw if abs(dvw) > 1e-3 else float('nan')
        check = apk >= 0.8
        if check and np.isfinite(ratio):
            ratios.append(ratio)
        print(f'  step {c[k, 1]:+.2f} -> {c[k + 1, 1]:+.2f} m/s: peak wheel accel {apk:.2f} m/s^2, wheel dv {dvw:+.3f}, '
              f'IMU dv {dvi:+.3f} (ratio {ratio:.2f}){"" if check else " (below 0.8 m/s^2: not counted)"}')
    med = float(np.median(ratios)) if ratios else float('nan')
    s_ok = np.isfinite(med) and med >= 0.75
    ok &= s_ok
    print(f'slip (coarse, IMU): median IMU / wheel dv {med:.2f} over {len(ratios)} steps (>= 0.75; 26 Oct floor 0.82 / 0.90): '
          f'{"PASS" if s_ok else "FAIL"}')
    print('FLOOR STEP TEST: ' + ('PASS' if ok else 'FAIL -> stop before the belt runs'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
