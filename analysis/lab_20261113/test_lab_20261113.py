import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import belt_loop
import clock_offset
import static_cal


def test_belt_loop():
    L = belt_loop.loop_lengths([53.2], 5, 0.278)
    assert abs(L[0] - 0.278 * 53.2 / 5) < 1e-12


def test_clock_offset_min_rtt():
    s = [(0.0, 0.010, 100.005 + 0.658), (1.0, 1.002, 1.001 + 0.658), (2.0, 2.020, 2.010 + 0.658)]
    off, bound, rtt, med = clock_offset.offsets(s)
    assert abs(off - 0.658) < 1e-9 and abs(rtt - 0.002) < 1e-9 and abs(bound - 0.001) < 1e-9


def synth(positions=(0, 100, 200, 300), cam_scale=0.8, cam_off=5.0, lid_scale=1.01, lid_off=-3.0, noise=0.3, seed=1):
    rng = np.random.default_rng(seed)
    t, P, tl, xl, wins = [], [], [], [], []
    dt, tt = 1 / 120, 0.0
    ux = np.array([0.03, -0.5, 0.86]); ux /= np.linalg.norm(ux)
    base = np.array([0.1, 0.07, 1.0])
    for k, pos in enumerate(positions):
        for _ in range(int(3 / dt)):                        # moving 3 s
            t.append(tt); P.append(np.full(3, np.nan)); tt += dt
        t0 = tt
        for _ in range(int(10 / dt)):
            t.append(tt); P.append(base + 1e-3 * (cam_off + cam_scale * pos) * ux + 1e-4 * rng.standard_normal(3)); tt += dt
        wins.append((t0, tt))
    t = np.array(t)
    tl = np.arange(0, t[-1], 0.1) + 5.0                     # robot clock 5 s ahead
    xl = np.full(len(tl), np.nan)
    for (a, b), pos in zip(wins, positions):
        xl[(tl >= a + 5) & (tl <= b + 5)] = lid_off + lid_scale * pos
    xl = xl + noise * rng.standard_normal(len(tl))
    k = np.isfinite(xl)
    return t, np.array(P), tl[k], xl[k], wins


def test_static_cal_recovers_fit():
    t, P, tl, xl, wins = synth()
    # lidar = off + b * camera: lid = lid_off + lid_scale*pos; cam = cam_off + cam_scale*pos
    w = static_cal.still_windows(t, P)
    assert len(w) == 4
    for (a, b), (ta, tb) in zip(w, wins):
        assert ta <= a <= tb and ta <= b <= tb
    res = static_cal.analyse(t, P, tl, xl, [0, 100, 200, 300], w, 5.0)
    a, b, r = res['lidar_vs_cam']
    assert abs(b - 1.01 / 0.8) < 0.01 and np.abs(r).max() < 1.0
    assert abs(res['cam_vs_ruler'][1] - 0.8) < 0.01
    assert 'scale' in '\n'.join(static_cal.report(res))


def test_quicklook_speed_changes_and_line():
    import pytest
    pytest.importorskip('rosbag2_py')
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_bringup'))
    try:
        import quicklook as q
    except Exception as e:          # ROS workspace not sourced
        pytest.skip(str(e))
    t = np.arange(0, 100, 1.0)
    v = np.where(t < 10, 0.0, 0.278)
    v = np.where(t >= 30, 0.417, v); v = np.where(t >= 50, 0.278, v); v = np.where(t >= 70, 0.139, v); v = np.where(t >= 95, 0.0, v)
    ch = q.speed_changes(t, v)
    assert [round(3.6 * c[3], 1) for c in ch] == [1.5, 1.0, 0.5]       # the stop is not a change
    tt = np.arange(0, 120, 0.1)
    f, a, r = q.line_num(tt, 5 * np.sin(2 * np.pi * 0.3 * tt))
    assert abs(f - 0.3) < 0.02 and abs(a - 5) < 0.5 and r > 10


def test_static_cal_treadmill_axis():
    t, P, tl, xl, wins = synth(cam_scale=1.0, cam_off=0.0)
    # camera series in "treadmill" coordinates: x along (1, 0, 0) in metres
    Q = np.full_like(P, np.nan)
    for k in range(len(t)):
        if np.isfinite(P[k]).all():
            Q[k] = np.array([0.001 * 0.0, 0, 0])
    for (a, b), pos in zip(wins, (0, 100, 200, 300)):
        k = (t >= a) & (t <= b)
        Q[k] = np.array([1e-3 * (7.0 + pos), 0.0, 0.0])
    res = static_cal.analyse(t, Q, tl, xl, [0, 100, 200, 300], static_cal.still_windows(t, Q), 5.0, fixed_axis=(1, 0, 0))
    assert abs(res['cam_vs_ruler'][1] - 1.0) < 1e-6 and abs(res['cam_vs_ruler'][0] - 7.0) < 1e-6


def test_static_cal_xy_tilt():
    rng = np.random.default_rng(3)
    ruler = np.array([[0, 0], [100, 0], [0, 40], [100, -40], [0, 0], [0, 0]], float)      # last two: roll +3 / -3 deg
    roll = np.array([0, 0, 0, 0, 3, -3.0])
    th, sc = np.radians(3.0), 0.9
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    cam_h, lid_h = 0.25, 0.60                        # lever arms [m]: shift (mm) = 1e3 h sin(roll)
    cam = np.array([sc * R @ r + [5.0, -2.0] + [0, 1e3 * cam_h * np.sin(np.radians(a))] for r, a in zip(ruler, roll)])
    lid = np.array([1.01 * r + [-3.0, 1.0] + [0, 1e3 * lid_h * np.sin(np.radians(a))] for r, a in zip(ruler, roll)])
    t, P, tl, xl, yl, wins = [], [], [], [], [], []
    dt, tt = 1 / 60, 0.0
    for c, l in zip(cam, lid):
        for _ in range(int(3 / dt)):
            t.append(tt); P.append(np.full(3, np.nan)); tt += dt
        a = tt
        for _ in range(int(10 / dt)):
            t.append(tt); P.append(np.array([0.001 * c[0], 0.001 * c[1], 1.0]) + 1e-4 * rng.standard_normal(3))
            tl.append(tt); xl.append(l[0] + 0.2 * rng.standard_normal()); yl.append(l[1] + 0.2 * rng.standard_normal()); tt += dt
        wins.append((a + 1, tt - 1))
    t, P, tl, xl, yl = map(np.array, (t, P, tl, xl, yl))
    imu = (tl, roll_series(tl, wins, roll), np.zeros_like(tl))
    res = static_cal.analyse_xy(t, P, tl, xl, yl, ruler, wins, 0.0, treadmill=True, roll_known=roll, imu=imu)
    f = res['cam_vs_ruler']
    assert abs(f['scale'] - 0.9) < 0.01 and abs(f['theta_deg'] - 3.0) < 0.3
    assert abs(res['lidar_vs_ruler']['scale'] - 1.01) < 0.02
    assert abs(res['tilt']['camera_roll_lever_m'] - cam_h) < 0.02 and abs(res['tilt']['lidar_roll_lever_m'] - lid_h) < 0.03
    assert abs(res['imu_roll_scale'] - 1.0) < 0.02
    assert 'lever arm' in '\n'.join(static_cal.report_xy(res))


def roll_series(tl, wins, roll):
    r = np.zeros_like(tl)
    for (a, b), v in zip(wins, roll):
        r[(tl >= a) & (tl <= b)] = v
    return r
