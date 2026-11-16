#!/usr/bin/env python3
"""|w_cmd / e_y|: lidar y error (additive on the measured y) -> yaw-rate command, closed lateral loop, design and identified plants.
Reuses LAWS / PLANTS / loop_L of lateral_validation.py.  No EKF in the model (the EKF filters the pose before the controller: the real
transfer is lower at high frequency), small angle, continuous controller, belt 1 km/h.
  PID:  w = -2 z wn yaw - (wn^2/vb)(y + n)           -> w/n = -(wn^2/vb) S
  SMC:  linearised in the boundary layer, K = q + kw/phi -> w/n = -(K lam / vb) S
  ADRC: n enters only through -wc^2 n / b0 (the ESO runs on the yaw-derived y')  -> w/n = -(wc^2/vb) S
S = 1/(1+L), L = loop_L (broken at w).  Also the time-domain peak of w after a y pulse (tilt artefact of a box hit)."""
import csv, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import lateral_validation as lv  # noqa: E402

VB = 0.278
PLANTS = dict(lv.PLANTS)
PLANTS['design nominal (k 1, tau 0.089, T 0.08)'] = PLANTS.pop('design nominal (k 1, tau 0.089, T 0.08)')
PLANTS['identified (k 0.66, tau 0.40, T 0, g 1.28)'] = {'k': 0.66, 'tau': 0.40, 'T': 0.0, 'g': 1.28}
PLANTS['identified, lag as dead time (k 0.66, tau 0.10, T 0.30, g 1.28)'] = {'k': 0.66, 'tau': 0.10, 'T': 0.30, 'g': 1.28}
LAWS = lv.LAWS


def n_gain(law):
    if law['kind'] == 'pid':
        return law['wn'] ** 2 / VB
    if law['kind'] == 'smc':
        return (law['q'] + law['kw'] / law['phi']) * law['lam'] / VB
    return law['wc'] ** 2 / VB


def tf(law, P, f):
    w_ = 2 * np.pi * np.asarray(f)
    return n_gain(law) / np.abs(1 + lv.loop_L(law, P, w_, VB))


def pulse_peak(law, P, amp=0.025, dur=0.5, T=5.0, dt=0.001, ctl_dt=0.02):
    """peak |w| within T s of a y measurement pulse n(t) = amp for dur s (true plant at rest, controller sees y + n)"""
    n = int(T / dt); nT = int(round(P['T'] / dt)); every = int(round(ctl_dt / dt))
    r = yaw = y = z1 = z2 = w = 0.0
    buf = [0.0] * (nT + 1); pk = 0.0
    for i in range(n):
        t = i * dt
        if i % every == 0:
            ey = y + (amp if t < dur else 0.0); eyaw = yaw
            if law['kind'] == 'pid':
                w = -2 * law['zeta'] * law['wn'] * eyaw - law['wn'] ** 2 / VB * ey
            elif law['kind'] == 'smc':
                s = eyaw + law['lam'] / VB * ey
                w = -law['lam'] * np.sin(yaw) - law['q'] * s - law['kw'] * np.clip(s / law['phi'], -1, 1)
            else:
                yd = VB * np.sin(yaw); e = yd - z1
                z1 += ctl_dt * (z2 + VB * w + 2 * law['wo'] * e); z2 += ctl_dt * law['wo'] ** 2 * e
                w = (-law['wc'] ** 2 * ey - 2 * law['wc'] * yd - z2) / VB
            w = float(np.clip(w, -0.5, 0.5))
        buf.append(w); wd = buf.pop(0)
        r += dt * (P['k'] * wd - r) / max(P['tau'], 1e-4); yaw += dt * r; y += dt * P['g'] * VB * np.sin(yaw)
        pk = max(pk, abs(w))
    return pk


if __name__ == '__main__':
    bands = {'post-hit oscillation 0.1-0.3 Hz': (0.1, 0.3), 'impact transient 0.3-1 Hz': (0.3, 1.0), 'lidar tilt / noise 1-3 Hz': (1.0, 3.0)}
    rows = []
    for pn, P in PLANTS.items():
        for ln, law in LAWS.items():
            r = {'plant': pn, 'law': ln, 'dc_gain_w_per_m': n_gain(law)}
            for bn, (a, b) in bands.items():
                f = np.geomspace(a, b, 60)
                r['|w/ey| geomean ' + bn + ' [rad/s per m]'] = float(np.exp(np.mean(np.log(tf(law, P, f)))))
            r['pulse peak |w| 25 mm / 0.5 s [rad/s]'] = pulse_peak(law, P)
            rows.append(r)
    keys = list(rows[0])
    with open(os.path.join(HERE, 'results', 'meas_to_steer.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(rows)
    for r in rows:
        print(r['plant'][:40], r['law'], ' '.join(f'{v:8.3f}' for k, v in r.items() if k not in ('plant', 'law')))
    # ratios fast / slow
    print()
    for pn in PLANTS:
        g = {r['law']: r for r in rows if r['plant'] == pn}
        for fast in ('pid', 'smc'):
            for slow in ('adrc', 'pidslow'):
                print(pn[:40], fast, '/', slow, ' '.join(f'{g[fast][k] / g[slow][k]:6.1f}' for k in keys[2:]))
