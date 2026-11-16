#!/usr/bin/env python3
"""Analysis of the next lab session's lateral excitation (docs/LAB_NEXT.md, part a).  Ready before the data exist; --selftest checks it on a simulated plant.

  python3 lateral_excitation.py --label proto_pid_ys_r1 --yaw-win 40,52 --ystep 70.0,0.010 [--belt-win b0,b1]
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
    print('selftest ok')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--label'); ap.add_argument('--yaw-win'); ap.add_argument('--ystep', help='t_step_s,dy_m (bag time)')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        selftest(); sys.exit(0)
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
