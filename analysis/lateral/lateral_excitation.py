#!/usr/bin/env python3
"""Analysis of the next lab session's lateral excitation (docs/LAB_NEXT.md, part a).  Ready before the data exist; --selftest checks it on a simulated plant.

  python3 lateral_excitation.py --label proto_pid_ys_r1 --yaw-win 40,52 --ystep 70.0,0.010 [--belt-win b0,b1]
  python3 lateral_excitation.py --open-loop-bag ~/erdem_jackal_data/bags/run_<time>_yaw_ol_r1     (belt stopped, +-0.1 rad/s for 1.5 s: docs/LAB_NEXT.md a2)
  python3 lateral_excitation.py --selftest

Per run it reports
  (1) yaw-rate plant from a window with a large yaw-rate command (the yaw setpoint step or the open-loop yaw-rate step): gyro z = k * lag(w_cmd(t - T), tau) + b,
      gain k, dead time T, lag tau (grid + least squares; T and tau separate only when the command has a fast edge: the fit also gives the best tau at T = 0 and the
      SSE ratio, a ratio < 1.1 means T and tau are NOT separable),
  (2) closed-loop lateral bandwidth from the y step (lidar y, 0-20 s after the step): 2nd-order fit with dead time (wn, zeta, td, R2) and the -3 dB bandwidth
      of wn^2 / (s^2 + 2 zeta wn s + wn^2),
  (3) the yaw-rate command / gyro std ratio as the identifiability flag (< 0.3: the command does not carry the yaw rate: do not use k).
"""
import argparse, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import lateral_validation as lv  # noqa: E402


def bandwidth_3db(wn, zeta):
    a = 1 - 2 * zeta ** 2
    return wn * np.sqrt(a + np.sqrt(a * a + 1))


def plant_from_window(t_w, w, t_g, gz, t0, t1, dt=0.01):
    g = np.arange(t0, t1, dt)
    wc = np.interp(g, t_w, w); gzc = np.interp(g, t_g, gz)
    best, byT = None, {}
    for T in np.arange(0.0, 0.52, 0.02):
        n = int(round(T / dt))
        wd = np.r_[np.full(n, wc[0]), wc[:len(wc) - n]] if n else wc
        for tau in (0.0, 0.03, 0.06, 0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.7):
            u = lv.lag1(wd, tau, dt)
            A = np.column_stack([u, np.ones_like(u)])
            c, *_ = np.linalg.lstsq(A, gzc, rcond=None)
            r = gzc - A @ c; sse = float(r @ r)
            if best is None or sse < best[0]:
                best = (sse, T, tau, c[0], c[1])
            if T == 0.0 and (T not in byT or sse < byT[T][0]):
                byT[T] = (sse, tau, c[0])
    sse, T, tau, k, b = best
    sse0, tau0, k0 = byT[0.0]
    return {'k': float(k), 'T': float(T), 'tau': float(tau), 'bias': float(b), 'r2': 1 - sse / float(((gzc - gzc.mean()) ** 2).sum()),
            'k_T0': float(k0), 'tau_T0': float(tau0), 'sse_ratio_T0': sse0 / sse, 'cmd_over_gyro_std': float(wc.std() / max(gzc.std(), 1e-9)),
            'separable': bool(sse0 / sse > 1.1)}


def ystep_bandwidth(t, y, t_step, dy, win=20.0):
    pre = (t >= t_step - 20) & (t < t_step)
    k = (t >= t_step) & (t <= t_step + win)
    r = (y[k] - np.median(y[pre])) / dy
    f = lv.fit_step(t[k] - t_step, r)
    f['bw_hz'] = float(bandwidth_3db(f['wn'], f['zeta']) / (2 * np.pi))
    f['noise_mm'] = float(1e3 * np.std(y[pre] - np.polyval(np.polyfit(t[pre], y[pre], 1), t[pre])))
    return f


TRACK, WHEEL_R = 0.37559, 0.098        # Jackal: track width, wheel radius [m] (nominal skid-steer kinematics; the effective track is larger)


def command_steps(t, w, thr=0.03):
    """[(t_on, t_off, w_level)] of the segments where |w| > thr"""
    on = np.abs(w) > thr
    out, i = [], 0
    while i < len(t):
        if on[i]:
            j = i
            while j + 1 < len(t) and on[j + 1]:
                j += 1
            out.append((float(t[i]), float(t[j]), float(np.median(w[i:j + 1]))))
            i = j + 1
        else:
            i += 1
    return out


def open_loop_fit(t_c, w, t_g, gz, t_j=None, v_left=None, v_right=None, pad=(1.0, 4.0)):
    """Open-loop yaw-rate steps (belt stopped): gain k, dead time T, lag tau from the gyro, and the same fit on the wheel-differential yaw rate
    (v_right - v_left) / TRACK (wheel speeds in m/s), whose k is the slip factor of the skid-steer turn against the nominal kinematics.
    Fit window: from the first step - pad[0] to the last step end + pad[1]; the per-step steady gain (gyro mean over the last 0.5 s of the hold / w) is also given."""
    st = command_steps(t_c, w)
    if not st:
        raise ValueError('no command step (|w| > 0.03 rad/s) in the recording')
    t0, t1 = st[0][0] - pad[0], st[-1][1] + pad[1]
    out = {'steps': [(round(a, 2), round(b - a, 2), round(c, 3)) for a, b, c in st], 'gyro': plant_from_window(t_c, w, t_g, gz, t0, t1)}
    out['gain_per_step'] = [float(np.mean(np.interp(np.arange(b - 0.5, b, 0.01), t_g, gz)) / c) for a, b, c in st]
    if t_j is not None and v_left is not None:
        yw = (np.asarray(v_right) - np.asarray(v_left)) / TRACK
        out['wheel'] = plant_from_window(t_c, w, t_j, yw, t0, t1)
    return out


def read_open_loop_bag(path):
    """command (<ns>/cmd_vel, else platform/cmd_vel), gyro z, left / right wheel speeds from a run_recorder / sysid bag -> arrays on the robot clock"""
    sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
    import quicklook as q
    d, cnt, t0, dur = q.read(path)
    ns = q.NS
    for c in (f'{ns}/platform/cmd_vel', f'{ns}/cmd_vel'):
        if d.get(c):
            cm = d[c]; break
    else:
        raise SystemExit('no cmd_vel / platform/cmd_vel in the bag')
    t_c = np.array([t - t0 for t, _ in cm]); w = np.array([m.twist.angular.z for _, m in cm])
    im = d[f'{ns}/sensors/imu_0/data']
    t_g = np.array([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec - t0 for _, m in im]); gz = np.array([m.angular_velocity.z for _, m in im])
    jj = d.get(f'{ns}/platform/joint_states', [])
    if jj:
        names = list(jj[0][1].name)
        L = [i for i, n in enumerate(names) if 'left' in n]; Rr = [i for i, n in enumerate(names) if 'right' in n]
        t_j = np.array([t - t0 for t, _ in jj])
        vel = np.array([list(m.velocity) for _, m in jj])
        return t_c, w, t_g, gz, t_j, WHEEL_R * vel[:, L].mean(1), WHEEL_R * vel[:, Rr].mean(1)
    return t_c, w, t_g, gz, None, None, None


def selftest():
    rng = np.random.default_rng(1)
    dt = 0.01; t = np.arange(0, 30, dt)
    w = np.where((t > 5) & (t < 9), 0.3, 0.0) - np.where((t > 12) & (t < 16), 0.3, 0.0)
    wd = np.r_[np.full(10, 0.0), w[:-10]]
    gz = 0.66 * lv.lag1(wd, 0.30, dt) + rng.normal(0, 0.004, len(t))
    p = plant_from_window(t, w, t, gz, 2, 26)
    print('plant (true k 0.66, T 0.10, tau 0.30):', {k: (round(v, 3) if not isinstance(v, bool) else v) for k, v in p.items()})
    assert abs(p['k'] - 0.66) < 0.05 and abs(p['T'] + p['tau'] - 0.40) < 0.08 and p['separable']
    # y step on the design plant (lv.sim_step uses a 1 cm step; rebuild y(t) from the simulation internals via a fine loop)
    law = lv.LAWS['pid']; P = lv.PLANTS['design nominal (k 1, tau 0.089, T 0.08)']
    out = lv.sim_step(law, P, Tsim=30.0)
    # sim_step returns metrics only: use its own fit as the reference and the step response of the fit for the round trip
    tt = np.arange(0, 60, 0.05); yy = 0.010 * lv.step2(tt - 20.0, out['wn'], out['zeta'], 0.2) + rng.normal(0, 0.0015, len(tt))
    f = ystep_bandwidth(tt, yy, 20.0, 0.010)
    print('y step (design nominal PID: wn %.2f zeta %.2f):' % (out['wn'], out['zeta']), {k: round(v, 3) for k, v in f.items()})
    assert abs(f['wn'] - out['wn']) < 0.25
    # open-loop yaw-rate steps +-0.1 rad/s for 1.5 s (belt stopped), gyro from k 0.66 / T 0.1 / tau 0.3, wheels from the nominal kinematics x 0.6
    tt = np.arange(0, 30, 0.02)
    wcm = np.zeros_like(tt)
    for a, sg in ((4, 1), (10, -1), (16, -1), (22, 1)):
        wcm[(tt >= a) & (tt < a + 1.5)] = 0.1 * sg
    wdd = np.r_[np.zeros(5), wcm[:-5]]
    gzz = 0.66 * lv.lag1(wdd, 0.30, 0.02) + rng.normal(0, 0.003, len(tt))
    yw = 0.6 * lv.lag1(wdd, 0.25, 0.02) + rng.normal(0, 0.003, len(tt))
    vl, vr = -yw * TRACK / 2, yw * TRACK / 2
    o = open_loop_fit(tt, wcm, tt, gzz, tt, vl, vr)
    print('open loop (true gyro k 0.66, T 0.10, tau 0.30):', {k: round(v, 3) if isinstance(v, float) else v for k, v in o['gyro'].items()}, 'wheel k %.3f' % o['wheel']['k'],
          'gain/step', [round(x, 2) for x in o['gain_per_step']])
    assert len(o['steps']) == 4 and abs(o['gyro']['k'] - 0.66) < 0.05 and abs(o['wheel']['k'] - 0.6) < 0.06
    print('selftest ok')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--label'); ap.add_argument('--yaw-win'); ap.add_argument('--ystep', help='t_step_s,dy_m (bag time)')
    ap.add_argument('--selftest', action='store_true'); ap.add_argument('--open-loop-bag', help='bag of the open-loop yaw-rate steps (belt stopped)')
    a = ap.parse_args()
    if a.selftest:
        selftest(); sys.exit(0)
    if a.open_loop_bag:
        o = open_loop_fit(*read_open_loop_bag(os.path.expanduser(a.open_loop_bag)))
        print('steps (t_on, duration, w):', o['steps'])
        for k in ('gyro', 'wheel'):
            if k in o:
                print(k, {kk: (round(v, 3) if isinstance(v, float) else v) for kk, v in o[k].items()})
        print('steady gyro gain per step:', [round(x, 3) for x in o['gain_per_step']])
        sys.exit(0)
    import lat_common as L
    R = L.load(a.label)
    if a.yaw_win:
        t0, t1 = (float(x) for x in a.yaw_win.split(','))
        p = plant_from_window(R['cmd'][:, 0], R['cmd'][:, 2], R['gyro'][:, 0], R['gyro'][:, 1], t0, t1)
        print(a.label, 'yaw plant:', {k: (round(v, 3) if not isinstance(v, bool) else v) for k, v in p.items()})
        if p['cmd_over_gyro_std'] < 0.3:
            print('  WARNING: the command does not carry the yaw rate here (std ratio < 0.3): k is not identified')
    if a.ystep:
        ts, dy = (float(x) for x in a.ystep.split(','))
        f = ystep_bandwidth(R['lid'][:, 0], R['lid'][:, 2], ts, dy)
        print(a.label, 'y step:', {k: round(v, 3) for k, v in f.items()})
