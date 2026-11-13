#!/usr/bin/env python3
"""Lateral validation from existing hardware data (PC only, 14 Nov 2026). Writes results/lateral_validation.md (+ results/lateral_*.csv).

A1 y steps of every protocol run (11 Nov 1.0 km/h, 13 Nov fast15 1.5 km/h): protocol_metrics numbers and a fitted 2nd-order step (wn, zeta, dead time) per step.
A2 steady lateral behaviour (no step, no box) per group: y / yaw spectrum peak, AR(2) natural frequency / damping on 2 Hz data, offset and drift; post-hit recovery of the box runs
   (hit = first IMU z |hp| > 3 m/s^2 after the laying event, analysis/disturbance/box_hits_20261113.py) fitted with a damped oscillation.
A3 plant identification from the recorded commands: w_cmd (supervisor output) -> gyro z (actual yaw rate): gain, dead time, lag, deadband; yaw -> y kinematics: dy/dt = g vb yaw + d(t).
A4 lateral closed loop of every controller law on the design plant and on the identified plant: simulated y step (overshoot, wn, zeta), linear Ms and crossover.
"""
import csv
import glob
import os
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import welch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'disturbance'))
import lat_common as L  # noqa: E402

PROTO = ['proto_pid_10_r1', 'proto_pid_10_r2', 'proto_pid_10_r3', 'proto_pidbase_10_r1', 'proto_pidbase_10_r2', 'proto_smc_10_r1', 'proto_smc_10_r2', 'proto_smc_10_r3',
         'proto_adrc_10_r1', 'proto_adrc_10_r2', 'proto_adrc_10_r3', 'fast15_pid_r1', 'fast15_smc_r1', 'fast15_adrc_r1']
BOX = ['box25_pid_r2', 'box25_pid_r3', 'box25_pid_r4', 'box25_smc_r2', 'box25_smc_r3', 'box25_smc_r4', 'box25_adrc_r2', 'box25_adrc_r3', 'box25_adrc_r4', 'box25_pidslow_r1', 'box25_pidslow_r2']


def group(lab):
    if 'pidslow' in lab:
        return 'pidslow'
    if 'pidbase' in lab:
        return 'pidbase'
    for c in ('adrc', 'smc', 'pid'):
        if f'_{c}_' in lab or lab.startswith(f'{c}_') or f'{c}_r' in lab:
            return c
    return '?'


def step2(t, wn, z, td, A=1.0):
    """Unit-ish 2nd-order step with dead time td."""
    tt = np.clip(t - td, 0, None)
    if z < 1:
        wd = wn * np.sqrt(1 - z * z)
        y = 1 - np.exp(-z * wn * tt) * (np.cos(wd * tt) + z / np.sqrt(1 - z * z) * np.sin(wd * tt))
    elif abs(z - 1) < 1e-6:
        y = 1 - np.exp(-wn * tt) * (1 + wn * tt)
    else:
        s1 = -wn * (z - np.sqrt(z * z - 1)); s2 = -wn * (z + np.sqrt(z * z - 1))
        y = 1 + (s2 * np.exp(s1 * tt) - s1 * np.exp(s2 * tt)) / (s1 - s2)
    return A * y


def fit_step(t, r):
    """r = normalised response (0 -> 1 nominal). Fit wn, zeta, td, A. Returns dict with R^2."""
    best = None
    for wn0 in (0.3, 0.7, 1.5):
        for z0 in (0.3, 0.7, 1.2):
            try:
                res = least_squares(lambda p: step2(t, p[0], p[1], p[2], p[3]) - r, [wn0, z0, 0.3, 1.0],
                                    bounds=([0.02, 0.05, 0.0, 0.3], [6.0, 3.0, 3.0, 2.0]))
            except Exception:
                continue
            if best is None or res.cost < best.cost:
                best = res
    p = best.x
    ss = np.sum((r - r.mean()) ** 2)
    return {'wn': float(p[0]), 'zeta': float(p[1]), 'td': float(p[2]), 'A': float(p[3]), 'r2': float(1 - 2 * best.cost / max(ss, 1e-12))}


def ystep_metrics(lab):
    from erdem_treadmill_tools import protocol_metrics as pm
    D, info = pm.read_bag(L.bag_of(lab), 1.9)
    m = pm.metrics(D)
    t = np.asarray(D['pose_t']); y = np.asarray(D['pose'])[:, 1]
    sp_t, sp = np.asarray(D['sp_t']), np.asarray(D['sp'])
    out = {'label': lab, 'group': group(lab)}
    for k, (name, i) in enumerate((('out', 3), ('back', 4))):
        ts = sp_t[i]; d = sp[i, 1] - sp[i - 1, 1]
        pre = (t >= ts - 20) & (t < ts)
        base = np.median(y[pre]); noise = np.std(y[pre] - np.polyval(np.polyfit(t[pre], y[pre], 1), t[pre]))
        w = (t >= ts) & (t <= ts + 20)
        r = (y[w] - base) / d if name == 'out' else (y[w] - base) / d
        f = fit_step(t[w] - ts, r)
        out.update({f'{name}_os': m[f'y_{name}_overshoot_pct'], f'{name}_rise': m[f'y_{name}_rise_s'], f'{name}_settle': m[f'y_{name}_settle_s'],
                    f'{name}_wn': f['wn'], f'{name}_zeta': f['zeta'], f'{name}_td': f['td'], f'{name}_A': f['A'], f'{name}_r2': f['r2'],
                    f'{name}_noise_mm': 1e3 * noise, f'{name}_snr': abs(d) / max(noise, 1e-9)})
    return out


if __name__ == '__main__' and 'a1' in sys.argv:
    rows = [ystep_metrics(l) for l in PROTO]
    for r in rows:
        print(f"{r['label']:22s} {r['group']:7s} out OS {r['out_os']:6.1f} wn {r['out_wn']:.2f} z {r['out_zeta']:.2f} td {r['out_td']:.2f} A {r['out_A']:.2f} R2 {r['out_r2']:.2f} noise {r['out_noise_mm']:.1f} mm SNR {r['out_snr']:.1f} |"
              f" back OS {r['back_os']:6.1f} wn {r['back_wn']:.2f} z {r['back_zeta']:.2f} R2 {r['back_r2']:.2f} noise {r['back_noise_mm']:.1f}")


def resample(t, x, g):
    return np.interp(g, t, x)


def lag1(x, tau, dt):
    if tau <= 0:
        return x.copy()
    a = dt / (tau + dt)
    y = np.empty_like(x); acc = x[0]
    for i, v in enumerate(x):
        acc += a * (v - acc); y[i] = acc
    return y


def deadband(x, d):
    return np.sign(x) * np.maximum(np.abs(x) - d, 0.0)


def plant_id(R, dt=0.01):
    """w_cmd -> gyro z over the belt run (engaged): gain k, dead time T, lag tau, deadband delta (grid), offset b. Fit on 0.02-3 Hz band-passed signals is not used: the raw
    signals are fitted with an offset; the disturbance-driven yaw rate is part of the residual."""
    b0, b1 = R['belt']
    g = np.arange(b0 + 5, b1 - 3, dt)
    w = resample(R['cmd'][:, 0], R['cmd'][:, 2], g)
    gz = resample(R['gyro'][:, 0], R['gyro'][:, 1], g)
    best = None
    for T in np.arange(0.0, 0.42, 0.02):
        n = int(round(T / dt))
        wd = np.r_[np.full(n, w[0]), w[:len(w) - n]] if n else w
        for tau in (0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.7):
            wl = lag1(wd, tau, dt)
            for dlt in (0.0, 0.001, 0.002, 0.003, 0.005, 0.008):
                u = deadband(wl, dlt)
                A = np.column_stack([u, np.ones_like(u)])
                c, *_ = np.linalg.lstsq(A, gz, rcond=None)
                res = gz - A @ c
                sse = float(res @ res)
                if best is None or sse < best[0]:
                    best = (sse, T, tau, dlt, c[0], c[1])
    sse, T, tau, dlt, k, b = best
    r2 = 1 - sse / float(((gz - gz.mean()) ** 2).sum())
    return {'k': float(k), 'T': float(T), 'tau': float(tau), 'deadband': float(dlt), 'bias': float(b), 'r2': float(r2), 'w_std': float(w.std()), 'gyro_std': float(gz.std())}


def kinematics(R, dt=0.1):
    """dy/dt (lidar, header stamps, 1 s smoothing) against vb * sin(yaw) (estimate yaw / belt speed): gain g, and the residual lateral velocity d(t)."""
    b0, b1 = R['belt']
    g = np.arange(b0 + 8, b1 - 3, dt)
    li = R['lid']
    y = resample(li[:, 0], li[:, 2], g); yaw = resample(li[:, 0], li[:, 3], g)
    vb = resample(R['est'][:, 0], R['est'][:, 4], g)
    n = int(round(1.0 / dt))
    k = np.ones(n) / n
    ys = np.convolve(np.pad(y, (n // 2, n - 1 - n // 2), mode='edge'), k, 'valid')
    yws = np.convolve(np.pad(yaw, (n // 2, n - 1 - n // 2), mode='edge'), k, 'valid')
    dy = np.gradient(ys, dt)
    u = vb * np.sin(yws)
    dyaw = np.gradient(yws, dt)
    A = np.column_stack([u, dyaw, np.ones_like(u)])                  # dy/dt = g vb sin(yaw) + l dyaw/dt + c  (l: lever arm of the pose point to the turning centre)
    c, *_ = np.linalg.lstsq(A, dy, rcond=None)
    A1 = np.column_stack([u, np.ones_like(u)]); c1, *_ = np.linalg.lstsq(A1, dy, rcond=None)
    d = dy - A @ c
    f, P = welch(d, fs=1 / dt, nperseg=min(len(d), 256))
    kk = (f >= 0.03) & (f <= 1.0)
    return {'g': float(c[0]), 'lever_m': float(c[1]), 'g_only': float(c1[0]), 'drift_mm_s': 1e3 * float(c[2]), 'd_rms_mm_s': 1e3 * float(np.std(d)), 'd_peak_hz': float(f[kk][np.argmax(P[kk])]),
            'r2': float(1 - np.var(d) / max(np.var(dy), 1e-12))}


if __name__ == '__main__' and 'a3' in sys.argv:
    for lab in PROTO + ['box25_pidslow_r1', 'box25_pidslow_r2']:
        R = L.load(lab)
        p = plant_id(R); kmt = kinematics(R)
        print(f"{lab:22s} {group(lab):7s} k {p['k']:.2f} T {p['T']:.2f} tau {p['tau']:.2f} db {p['deadband']:.3f} R2 {p['r2']:.2f} w_std {p['w_std']:.4f} gyro_std {p['gyro_std']:.4f} |"
              f" kin g {kmt['g']:.2f} (g alone {kmt['g_only']:.2f}) lever {kmt['lever_m']:+.3f} m drift {kmt['drift_mm_s']:+.2f} mm/s d_rms {kmt['d_rms_mm_s']:.2f} d_peak {kmt['d_peak_hz']:.3f} Hz R2 {kmt['r2']:.2f}")


# ---------------------------------------------------------------- A4: lateral closed loop on a plant ----------------------------------------------------------------
LAWS = {'pid': {'kind': 'pid', 'wn': 1.0, 'zeta': 0.8}, 'pidslow': {'kind': 'pid', 'wn': 0.2262, 'zeta': 1.0},
        'smc': {'kind': 'smc', 'lam': 0.7, 'q': 0.9517, 'kw': 0.01, 'phi': 0.04203}, 'adrc': {'kind': 'adrc', 'wc': 0.2262, 'wo': 1.131}}
PLANTS = {'design nominal (k 1, tau 0.089, T 0.08)': {'k': 1.0, 'tau': 0.089, 'T': 0.08, 'g': 1.0},
          'design conservative (k 1, tau 0.125, T 0.08)': {'k': 1.0, 'tau': 0.125, 'T': 0.08, 'g': 1.0}}


def sim_step(law, P, vb=0.278, dy=0.010, Tsim=40.0, dt=0.001, ctl_dt=0.02, deadband_=0.0):
    """y step of dy at t = 0 on the lateral plant: r' = (k w(t - T) - r) / tau, yaw' = r, y' = g vb sin(yaw). Controller at 50 Hz on the true y / yaw (EKF assumed ideal)."""
    n = int(Tsim / dt); nT = int(round(P['T'] / dt)); every = int(round(ctl_dt / dt))
    r = yaw = y = 0.0; z1 = z2 = 0.0; w = 0.0
    buf = [0.0] * (nT + 1)
    Y = np.empty(n); W = np.empty(n)
    for i in range(n):
        if i % every == 0:
            ey = y - dy; eyaw = yaw
            if law['kind'] == 'pid':
                w = -2 * law['zeta'] * law['wn'] * eyaw - law['wn'] ** 2 / vb * ey
            elif law['kind'] == 'smc':
                s = eyaw + law['lam'] / vb * ey
                w = -law['lam'] / vb * vb * np.sin(yaw) - law['q'] * s - law['kw'] * np.clip(s / law['phi'], -1, 1)
            else:
                yd = vb * np.sin(yaw); b0 = vb
                e = yd - z1
                z1 += ctl_dt * (z2 + b0 * w + 2 * law['wo'] * e); z2 += ctl_dt * (law['wo'] ** 2 * e)
                w = (-law['wc'] ** 2 * ey - 2 * law['wc'] * yd - z2) / b0
            w = float(np.clip(w, -1.0, 1.0))
        buf.append(w); wd = buf.pop(0)
        u = np.sign(wd) * max(abs(wd) - deadband_, 0.0)
        r += dt * (P['k'] * u - r) / max(P['tau'], 1e-4)
        yaw += dt * r
        y += dt * P['g'] * vb * np.sin(yaw)
        Y[i] = y; W[i] = w
    t = np.arange(n) * dt
    rr = Y / dy
    os_ = 100 * max(0.0, rr.max() - 1)
    k = t <= 20
    f = fit_step(t[k][::50], rr[k][::50])
    i10 = np.argmax(rr >= 0.1); i90 = np.argmax(rr >= 0.9)
    return {'os': os_, 'wn': f['wn'], 'zeta': f['zeta'], 'rise': float(t[i90] - t[i10]) if rr.max() >= 0.9 else np.nan, 'w_pk': float(np.abs(W).max())}


def loop_L(law, P, w_, vb=0.278):
    """Loop transfer broken at w (negative feedback convention L = -C P), small-angle linear plant, delay exact, controller continuous (50 Hz neglected)."""
    s = 1j * w_
    Pyaw = P['k'] * np.exp(-s * P['T']) / (s * (P['tau'] * s + 1))
    Py = P['g'] * vb * Pyaw / s
    if law['kind'] == 'pid':
        return 2 * law['zeta'] * law['wn'] * Pyaw + law['wn'] ** 2 / vb * Py
    if law['kind'] == 'smc':
        K = law['q'] + law['kw'] / law['phi']
        return (law['lam'] + K) * Pyaw + K * law['lam'] / vb * Py
    wc, wo, b0 = law['wc'], law['wo'], vb
    yd = vb * Pyaw                      # ADRC's kinematic y' uses its own vb, not the plant's g
    # ESO with input w_in = 1 and measurement yd: (s + 2 wo) z1 - z2 = b0 + 2 wo yd ; s z2 = wo^2 (yd - z1)
    # => z2 = wo^2 (yd - z1) / s ; (s + 2 wo) z1 - wo^2 (yd - z1)/s = b0 + 2 wo yd
    z1 = (b0 + 2 * wo * yd + wo ** 2 * yd / s) / (s + 2 * wo + wo ** 2 / s)
    z2 = wo ** 2 * (yd - z1) / s
    w_out = (-wc ** 2 * Py - 2 * wc * yd - z2) / b0
    return -w_out


def margins(law, P):
    w_ = np.logspace(-3, np.log10(np.pi / 0.02), 20000)
    Lw = loop_L(law, P, w_)
    S = 1 / (1 + Lw)
    ms = float(np.abs(S).max()); w_ms = float(w_[np.argmax(np.abs(S))])
    mag = np.abs(Lw)
    cross = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    wc_ = float(w_[cross[-1]]) if len(cross) else np.nan
    pm = float(180 + np.degrees(np.angle(Lw[cross[-1]]))) if len(cross) else np.nan
    return {'Ms': ms, 'wc': wc_, 'PM': pm, 'w_Ms': w_ms}


if __name__ == '__main__' and 'a4' in sys.argv:
    P = dict(PLANTS)
    P['identified (k 0.65, tau 0.35, T 0, g 1.25)'] = {'k': 0.65, 'tau': 0.35, 'T': 0.0, 'g': 1.25}
    P['identified, lag as dead time (k 0.65, tau 0.1, T 0.25, g 1.25)'] = {'k': 0.65, 'tau': 0.10, 'T': 0.25, 'g': 1.25}
    for pn, pp in P.items():
        for ln, law in LAWS.items():
            st = sim_step(law, pp); mg = margins(law, pp)
            print(f'{pn:62s} {ln:8s} step OS {st["os"]:6.1f} % wn {st["wn"]:.2f} zeta {st["zeta"]:.2f} rise {st["rise"]:.2f} | Ms {mg["Ms"]:.2f} crossover {mg["wc"]:.3f} rad/s PM {mg["PM"]:.0f}')


# ---------------------------------------------------------------- A2: steady lateral behaviour and post-hit recovery ----------------------------------------------------------------
def quiet_segments(lab, R):
    """Windows without steps / boxes, belt running and engaged: protocol runs from the setpoint events, box runs = belt run minus [laying - 2, hit + 15]."""
    b0, b1 = R['belt']
    if lab.startswith(('proto', 'fast15')):
        from erdem_treadmill_tools import protocol_metrics as pm
        D, _ = pm.read_bag(L.bag_of(lab), 1.9)
        st = np.asarray(D['sp_t']) - R['t0']; ts = D['t_stop'] - R['t0']
        return [(st[1] - 18, st[1]), (st[2] + 8, st[3]), (st[4] + 10, ts)]
    import box_hits_20261113 as bh
    import box_20261113 as bx
    Rb = bx.load(lab, -0.002)
    hits, ev = bh.find_hits(Rb)
    cut = [(min(h['lay'] + [h['hit']]) - 2, h['hit'] + 15) for h in hits]
    seg, a = [], b0 + 12
    for c0, c1 in sorted(cut):
        if c0 - a > 6:
            seg.append((a, c0))
        a = max(a, c1)
    if b1 - 4 - a > 6:
        seg.append((a, b1 - 4))
    return seg


def ar2(series, dt):
    """Pooled AR(2) on a list of detrended segments: x_k = a1 x_{k-1} + a2 x_{k-2} + e -> continuous poles -> (wn, zeta); None if the poles are real (overdamped / not oscillatory)."""
    X, Y = [], []
    for x in series:
        for k in range(2, len(x)):
            X.append([x[k - 1], x[k - 2]]); Y.append(x[k])
    if len(Y) < 20:
        return None
    a, *_ = np.linalg.lstsq(np.array(X), np.array(Y), rcond=None)
    z = np.roots([1, -a[0], -a[1]])
    s = np.log(z.astype(complex)) / dt
    s0 = s[np.argmax(np.abs(s.imag))]
    wn = float(np.abs(s0)); zeta = float(-s0.real / max(wn, 1e-9))
    return {'wn': wn, 'zeta': zeta, 'f_hz': wn * np.sqrt(max(1 - zeta ** 2, 0)) / (2 * np.pi), 'complex': bool(abs(z[0].imag) > 1e-9), 'n': len(Y)}


def steady_stats(lab):
    R = L.load(lab)
    seg = quiet_segments(lab, R)
    li = R['lid']
    ys, yws, means, slopes, spec = [], [], [], [], []
    for a, b in seg:
        g = np.arange(a, b, 0.1)
        if len(g) < 40:
            continue
        y = 1e3 * resample(li[:, 0], li[:, 2], g); yaw = np.degrees(resample(li[:, 0], li[:, 3], g))
        means.append(float(y.mean())); slopes.append(float(np.polyfit(g, y, 1)[0] * 60))
        yd = y - np.polyval(np.polyfit(g, y, 1), g)
        ywd = yaw - np.polyval(np.polyfit(g, yaw, 1), g)
        ys.append(yd[::2]); yws.append(ywd[::2])
        f, P = welch(yd, fs=10, nperseg=len(yd)); f2, P2 = welch(ywd, fs=10, nperseg=len(ywd)); spec.append((f, P, P2, b - a))
    # length-weighted spectrum on a common grid
    fg = np.linspace(0.02, 1.0, 200)
    if not spec:
        fpk = fpkw = np.nan
    else:
        Pm = sum(np.interp(fg, f, P) * T for f, P, P2, T in spec) / sum(T for *_, T in spec)
        Pw = sum(np.interp(fg, f, P2) * T for f, P, P2, T in spec) / sum(T for *_, T in spec)
        kk = fg >= 0.03
        fpk = float(fg[kk][np.argmax(Pm[kk])]); fpkw = float(fg[kk][np.argmax(Pw[kk])])
    return {'label': lab, 'group': group(lab), 'T': float(sum(b - a for a, b in seg)), 'y_mean': float(np.average(means, weights=[len(x) for x in ys])) if means else np.nan,
            'y_std': float(np.std(np.concatenate(ys))) if ys else np.nan, 'drift': float(np.median(slopes)) if slopes else np.nan,
            'f_peak': fpk, 'f_peak_yaw': fpkw, 'ar_y': ar2(ys, 0.2), 'ar_yaw': ar2(yws, 0.2), 'yaw_std': float(np.std(np.concatenate(yws))) if yws else np.nan,
            'belt_rev_hz': float(np.median(R['est'][:, 4][R['est'][:, 4] > 0.2]) / 3.29)}


def damped(t, A, sig, wd, ph, c):
    return A * np.exp(-sig * t) * np.sin(wd * t + ph) + c


def hit_fits(lab):
    import box_hits_20261113 as bh
    import box_20261113 as bx
    Rb = bx.load(lab, -0.002)
    hits, ev = bh.find_hits(Rb)
    out = []
    for h in hits:
        th, base = h['hit'], h['base']
        for nm, k_, sc in (('y', 1, 1e3), ('yaw', 2, 57.2958)):
            t = Rb['lid_t']; x = sc * Rb['lid'][:, k_]
            pre = (t >= base[0]) & (t <= base[1]); w = (t >= th + 0.3) & (t <= th + 12)
            if w.sum() < 30:
                continue
            tt, xx = t[w] - th, x[w] - np.median(x[pre])
            best = None
            for wd0 in (0.3, 0.7, 1.2):
                for sg0 in (0.05, 0.3, 1.0):
                    try:
                        r = least_squares(lambda p: damped(tt, *p) - xx, [np.ptp(xx) / 2, sg0, wd0, 0.0, 0.0],
                                          bounds=([-200, 0.0, 0.05, -np.pi, -100], [200, 5.0, 4.0, np.pi, 100]))
                    except Exception:
                        continue
                    if best is None or r.cost < best.cost:
                        best = r
            if best is None:
                continue
            A, sig, wd, ph, c = best.x
            wn = float(np.hypot(sig, wd)); zeta = float(sig / wn)
            r2 = 1 - 2 * best.cost / max(np.sum((xx - xx.mean()) ** 2), 1e-12)
            out.append({'label': lab, 'group': group(lab), 'hit': th, 'sig': nm, 'wn': wn, 'zeta': zeta, 'f_hz': wd / (2 * np.pi), 'r2': float(r2)})
    return out


if __name__ == '__main__' and 'a2h' in sys.argv:
    for lab in BOX:
        for f in hit_fits(lab):
            print(f"  hit {f['label']:18s} {f['group']:7s} {f['hit']:6.1f} {f['sig']:3s} wn {f['wn']:.2f} z {f['zeta']:.2f} f {f['f_hz']:.3f} R2 {f['r2']:.2f}")

if __name__ == '__main__' and 'a2' in sys.argv:
    for lab in PROTO + BOX:
        s = steady_stats(lab)
        ay, aw = s['ar_y'], s['ar_yaw']
        print(f"{lab:22s} {s['group']:7s} T {s['T']:5.0f} s y mean {s['y_mean']:+5.1f} std {s['y_std']:.2f} drift {s['drift']:+.1f} mm/min peak y {s['f_peak']:.3f} yaw {s['f_peak_yaw']:.3f} Hz (belt rev {s['belt_rev_hz']:.3f}) | AR y "
              + (f"wn {ay['wn']:.2f} z {ay['zeta']:.2f} f {ay['f_hz']:.3f}" if ay else '-') + ' | AR yaw ' + (f"wn {aw['wn']:.2f} z {aw['zeta']:.2f} f {aw['f_hz']:.3f}" if aw else '-'))
    for lab in BOX:
        for f in hit_fits(lab):
            print(f"  hit {f['label']:18s} {f['group']:7s} {f['hit']:6.1f} {f['sig']:3s} wn {f['wn']:.2f} z {f['zeta']:.2f} f {f['f_hz']:.3f} R2 {f['r2']:.2f}")


# ---------------------------------------------------------------- report ----------------------------------------------------------------
def med(xs):
    xs = [x for x in xs if x is not None and np.isfinite(x)]
    return (float(np.median(xs)), float(min(xs)), float(max(xs)), len(xs)) if xs else (np.nan, np.nan, np.nan, 0)


def fm(m, f='{:.2f}'):
    return '-' if not m[3] else f'{f.format(m[0])} [{f.format(m[1])} .. {f.format(m[2])}] (n {m[3]})'


def write_csv(path, rows):
    keys = sorted({k for r in rows for k in r if not isinstance(r[k], dict)})
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in keys})


def report():
    O = os.path.join(HERE, 'results')
    st = [ystep_metrics(l) for l in PROTO]
    pid_ = []
    for lab in PROTO + ['box25_pidslow_r1', 'box25_pidslow_r2']:
        R = L.load(lab); p = plant_id(R); k_ = kinematics(R)
        pid_.append(dict(label=lab, group=group(lab), **p, **{'kin_' + a: b for a, b in k_.items()}))
    ss = [steady_stats(l) for l in PROTO + BOX]
    hf = [f for l in BOX for f in hit_fits(l)]
    write_csv(os.path.join(O, 'lateral_ysteps.csv'), st); write_csv(os.path.join(O, 'lateral_plant_id.csv'), pid_)
    write_csv(os.path.join(O, 'lateral_steady.csv'), [{k: v for k, v in s.items() if not isinstance(v, dict)} for s in ss]); write_csv(os.path.join(O, 'lateral_hit_fits.csv'), hf)
    ident = [p for p in pid_ if p['group'] in ('pid', 'pidbase', 'smc') and p['label'].startswith('proto')]
    kI = float(np.median([p['k'] for p in ident])); tauI = float(np.median([p['tau'] for p in ident])); gI = float(np.median([p['kin_g'] for p in ident]))
    PL = dict(PLANTS); PL[f'identified (k {kI:.2f}, tau {tauI:.2f}, T 0, g {gI:.2f})'] = {'k': kI, 'tau': tauI, 'T': 0.0, 'g': gI}
    PL[f'identified, lag as dead time (k {kI:.2f}, tau 0.10, T {tauI - 0.1:.2f}, g {gI:.2f})'] = {'k': kI, 'tau': 0.10, 'T': tauI - 0.1, 'g': gI}
    sims = {(pn, ln): (sim_step(law, pp), margins(law, pp)) for pn, pp in PL.items() for ln, law in LAWS.items()}
    G = ['pid', 'pidbase', 'smc', 'adrc']
    L_ = ['# Lateral validation from existing hardware data (14 Nov 2026, PC only)\n',
          'Script `analysis/lateral/lateral_validation.py` (`report`), CSVs next to this file. Runs: 11 Nov protocol runs at 1.0 km/h (tuned PID r1-r3, baseline PID r1-r2, SMC r1-r3, ADRC r1-r3), 13 Nov fast15 (1.5 km/h, PID / SMC / ADRC r1), 13 Nov box runs (PID r2-r4, SMC r2-r4, ADRC r2-r4, pidslow r1-r2). '
          'Lidar pose with header stamps, supervisor command `/<ns>/cmd_vel`, IMU gyro z. Hit timing as in `analysis/disturbance/box_hits_20261113.py`.\n']
    L_.append('## A1. +10 mm y steps (protocol runs): per run\n')
    L_.append('Overshoot / rise / settling from `protocol_metrics` (lidar pose); 2nd-order fit of the normalised response 0-20 s after the step (wn, zeta, dead time, gain A); noise = detrended y std in the 20 s before the step, SNR = 10 mm / noise.\n')
    L_.append('| run | group | out: OS [%] / rise [s] | out: wn / zeta / td / A (R2) | back: OS [%] / rise [s] | back: wn / zeta (R2) | noise [mm] / SNR |')
    L_.append('|---|---|---|---|---|---|---|')
    for r in st:
        L_.append(f"| {r['label']} | {r['group']} | {r['out_os']:.0f} / {r['out_rise']:.1f} | {r['out_wn']:.2f} / {r['out_zeta']:.2f} / {r['out_td']:.2f} / {r['out_A']:.2f} ({r['out_r2']:.2f}) | {r['back_os']:.0f} / {r['back_rise']:.1f} | {r['back_wn']:.2f} / {r['back_zeta']:.2f} ({r['back_r2']:.2f}) | {r['out_noise_mm']:.1f} / {r['out_snr']:.0f} |")
    L_.append('\n**Per controller** (median [min .. max], both step directions pooled for wn / zeta; out and back overshoot separately):\n')
    L_.append('| group | OS out [%] | OS back [%] | wn [rad/s] | zeta | design wn / zeta |')
    L_.append('|---|---|---|---|---|---|')
    des = {'pid': '1.0 / 0.8', 'pidbase': '1.0 / 0.8 (same lateral law)', 'smc': 'about 1.2 / 1.2 (linear, sim)', 'adrc': '0.226 / 1.0 (+ ESO)'}
    for g_ in G:
        rr = [r for r in st if r['group'] == g_]
        L_.append(f"| {g_} | {fm(med([r['out_os'] for r in rr]), '{:.0f}')} | {fm(med([r['back_os'] for r in rr]), '{:.0f}')} | {fm(med([r['out_wn'] for r in rr] + [r['back_wn'] for r in rr]))} | "
                  f"{fm(med([r['out_zeta'] for r in rr] + [r['back_zeta'] for r in rr]))} | {des[g_]} |")
    L_.append('\n## A3. Plant identified from the recorded commands (w_cmd -> gyro z, yaw -> y)\n')
    L_.append('Least squares over the belt run: gyro z = k * deadband(lag(w_cmd(t - T), tau)) + b (grid over T 0-0.4 s, tau 0-0.7 s, deadband 0-8 mrad/s); kinematics dy/dt = g vb sin(yaw) + l dyaw/dt + c (1 s smoothing). '
              'Closed-loop data: the yaw rate driven by the belt / terrain is part of the residual (R2), and the fit is only meaningful where the command carries most of the yaw rate.\n')
    L_.append('| run | group | k | T [s] | tau [s] | deadband [rad/s] | R2 | w_cmd std / gyro std [mrad/s] | kinematic g | lever l [m] | lateral drift c [mm/s] |')
    L_.append('|---|---|---:|---:|---:|---:|---:|---|---:|---:|---:|')
    for p in pid_:
        L_.append(f"| {p['label']} | {p['group']} | {p['k']:.2f} | {p['T']:.2f} | {p['tau']:.2f} | {p['deadband']:.3f} | {p['r2']:.2f} | {1e3 * p['w_std']:.1f} / {1e3 * p['gyro_std']:.1f} | {p['kin_g']:.2f} | {p['kin_lever_m']:+.2f} | {p['kin_drift_mm_s']:+.2f} |")
    L_.append(f'\nIdentified plant (median of the 1.0 km/h PID / baseline PID / SMC runs, where the command carries the yaw rate): **yaw-rate gain k = {kI:.2f}** (skid-steer: the robot turns at about two thirds of the commanded rate), '
              f'**lag about {tauI:.2f} s** (dead time and lag are not separable from these data), no deadband resolved; **kinematic gain g = {gI:.2f}** (dy/dt larger than vb sin(yaw) by about a quarter: lidar yaw under-reads the heading of the lateral motion, '
              'or a yaw-correlated lateral slip). For ADRC and pidslow the command is 5-15x smaller than the measured yaw rate (w_cmd std 0.5-1.3 mrad/s, gyro std 6-18 mrad/s): their yaw motion is not command-driven and k is meaningless there.\n')
    L_.append('## A4. Lateral loop on the design plant and on the identified plant (simplified model: no EKF, small angle, 50 Hz controller, no disturbance)\n')
    L_.append('Sanity check: on the design nominal plant this model gives lateral Ms 1.31 (PID) / 1.32 (SMC) against 1.329 / 1.331 of the Simulink linearization (nominal); ADRC 1.17 against 1.356 (the Simulink model includes the EKF and the lidar timing, which matter more for the ESO).\n')
    L_.append('| plant | law | sim y step: OS [%] / wn / zeta | Ms | crossover [rad/s] | PM [deg] |')
    L_.append('|---|---|---|---:|---:|---:|')
    for (pn, ln), (s_, m_) in sims.items():
        L_.append(f"| {pn} | {ln} | {s_['os']:.1f} / {s_['wn']:.2f} / {s_['zeta']:.2f} | {m_['Ms']:.2f} | {m_['wc']:.2f} | {m_['PM']:.0f} |")
    L_.append('\n## A2. Steady lateral behaviour (no step, no box) and post-hit recovery\n')
    L_.append('Quiet windows: protocol runs t0+12..t0+30, x-step back + 8 s .. y step, y back + 10 s .. stop; box runs: belt run minus [laying - 2 s, hit + 15 s] (mostly too short: the first box was laid soon after the belt start). '
              'Spectrum: Welch on the detrended lidar y / yaw, length-weighted over the windows. (AR(2) fits were tried and are dominated by the lidar noise; not used.)\n')
    L_.append('| run | group | quiet time [s] | y mean [mm] | y std [mm] | drift [mm/min] | y peak [Hz] | yaw peak [Hz] | belt revolution [Hz] |')
    L_.append('|---|---|---:|---:|---:|---:|---:|---:|---:|')
    for s in ss:
        if s['T'] > 5:
            L_.append(f"| {s['label']} | {s['group']} | {s['T']:.0f} | {s['y_mean']:+.1f} | {s['y_std']:.2f} | {s['drift']:+.1f} | {s['f_peak']:.3f} | {s['f_peak_yaw']:.3f} | {s['belt_rev_hz']:.3f} |")
    L_.append('\n**Post-hit yaw recovery** (lidar yaw 0.3-12 s after the hit, fitted A exp(-sigma t) sin(wd t + phi) + c; wn = sqrt(sigma^2 + wd^2), zeta = sigma / wn; fits with R2 < 0.6 excluded):\n')
    L_.append('| group | wn [rad/s] | zeta | f [Hz] |')
    L_.append('|---|---|---|---|')
    for g_ in ('pid', 'smc', 'adrc', 'pidslow'):
        ff = [f for f in hf if f['group'] == g_ and f['sig'] == 'yaw' and f['r2'] >= 0.6 and f['wn'] > 0.2]
        L_.append(f"| {g_} | {fm(med([f['wn'] for f in ff]))} | {fm(med([f['zeta'] for f in ff]))} | {fm(med([f['f_hz'] for f in ff]), '{:.3f}')} |")
    open(os.path.join(O, 'lateral_validation.md'), 'w').write('\n'.join(L_) + '\n' + SUMMARY_TEXT)
    print('\n'.join(L_))


SUMMARY_TEXT = '''
## Answers (plain)

1. **y steps on hardware.** Tuned PID: wn 1.1 rad/s (design 1.0) but zeta about 0.25 (design 0.8): overshoot 25 % out, 79 % back (median); the design-plant model gives < 1 %. Baseline PID (same lateral law) the same.
   SMC wn 1.1, zeta 0.64; ADRC wn 0.26 (design 0.226), overshoot 10 % / 0 %. The "about 120 %" is one step (proto_pidbase_10_r1, the step landed on a lateral burst); single steps have SNR 3-8 (10 mm against 1.3-3.2 mm of
   lateral noise) and fit R2 0.5-0.9, so per-run numbers scatter; the per-controller medians are the usable result. Back steps overshoot more than out steps for PID / SMC in every run (direction asymmetry, not explained).
2. **Identified plant against the design plant.** Yaw-rate gain k about 0.66 (skid-steer slip: the robot turns at two thirds of the commanded rate) and about 0.4 s of lag (design: k 1, 0.09 s lag + 0.08 s dead time); kinematic gain g about 1.3.
   With it, the simplified lateral model predicts for the tuned PID overshoot 23 %, zeta 0.43, **lateral Ms 1.9-2.1 instead of 1.31 (design nominal; Simulink 1.40 worst case)**; SMC 1.6-1.9, ADRC 1.7, pidslow 1.12. Crossover: PID 1.2, SMC 1.2-1.3, ADRC 0.36, pidslow 0.32 rad/s.
   This explains about half of the PID's lost damping; the hardware zeta (0.25) is lower still (estimator / lidar timing, passive yaw dynamics on the belt, not modelled). **The common-Ms premise therefore holds for the longitudinal loop only; on hardware
   the lateral loops of PID, SMC and ADRC sit near Ms 1.6-2.1, pidslow near 1.1.** Treat the sim lateral numbers (and the 12 % y-step overshoot) as design values, not predictions.
3. **Steady lateral behaviour.** PID and SMC show the same lightly damped lateral mode at 0.163-0.168 Hz (about 1.05 rad/s) in y and yaw at 1.0 and 1.5 km/h (not a belt harmonic: one revolution is 0.081 / 0.134 Hz), consistent with their y steps.
   Post-hit yaw recovery: PID / SMC wn about 1.0 rad/s, zeta about 0.15; ADRC wn about 0.9, zeta about 0.4; pidslow wn about 0.67, zeta about 0.5. pidslow in its quiet windows (54 s / 20 s before the first box): peak 0.050-0.054 Hz, offset -5.8 / -7.8 mm.
   ADRC: 0.42-0.44 Hz in two 1.0 km/h runs (small: y std 1.3 mm; not predicted by the model, unexplained), 0.054 Hz at 1.5 km/h.
4. **Is pidslow's hardware lateral behaviour close to ADRC's?** By design yes (the same poles without the ESO), and with the identified plant the model gives nearly the same bandwidth (crossover 0.32 against 0.36 rad/s; zeta 0.71 / 0.82) but a different robustness (Ms 1.12 against 1.74: the ESO).
   In the data both command so little (w_cmd std 0.5-1.3 mrad/s against 6-18 mrad/s of measured yaw rate) that their yaw motion is driven by the belt and the boxes, not by the controller: the closed-loop bandwidth cannot be measured from these runs.
   **The 0.155 Hz "burst frequency" of pidslow is a quick-look artefact:** its steady window spans both box hits; in the quiet windows pidslow peaks at 0.05 Hz like ADRC at 1.5 km/h (0.054 Hz), not at the PID's 0.168 Hz (flag: quick-look burst
   frequencies of box runs are contaminated by the drops).

**Decision.** Existing data are **consistent with, but do not demonstrate,** "pidslow matches ADRC's lateral bandwidth": there is no hardware y step for pidslow and its lateral motion in the box runs is not command-driven.
**One pidslow protocol run with the y step is needed** to state it as a measured result (about 7 min; with the 10 mm step's SNR of about 6, a second pidslow run would make the wn / zeta estimate usable, as for ADRC).
Independently of that run, the paper should report the lateral loop as **not at equal Ms on hardware** (identified plant: PID / SMC / ADRC 1.6-2.1).
'''

if __name__ == '__main__' and 'report' in sys.argv:
    report()
