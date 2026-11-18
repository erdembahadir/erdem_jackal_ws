#!/usr/bin/env python3
"""Item 1 (round c): is the drift-test y steady? Per run (A-D, r1/r2), EKF y over the analysis window (belt start + 20 s .. belt stop - 3 s, as lab_20261118/drift.py):
 - linear slope (mm/min) with a moving-block-bootstrap 95 % interval,
 - first-order extrapolation with the KNOWN closed-loop time constant: y(t) = y_inf + (y0 - y_inf) exp(-(t - t0)/tau), least squares in (y_inf, y0), tau = slowest closed-loop
   pole of the simplified lateral loop (poles_lateral(): design / identified plants; the range over the three plants is reported, the longest tau is the conservative one),
 - the same with tau FITTED (grid 1-300 s; reported with the profile range where the RSS is within the 95 % F-limit),
 - group means (r1, r2) of y_inf and pairwise differences with a run-level block bootstrap.
Needs ROS (source ~/erdem_env.sh). Run from this folder. Output: drift_extrapolation.csv, drift_extrapolation.txt"""
import csv, sys, math
import numpy as np
sys.path.insert(0, '../lateral'); sys.path.insert(0, '../robot_bringup')
import lat_common as L
from scipy.interpolate import pade
VB = 0.27
RUNS = [(g, r) for g in 'ABCD' for r in ('r1', 'r2')]
LAW = {'A': ('pid', 1.0, 0.0), 'B': ('pid', 1.0, 0.01), 'C': ('adrc', 1.0, 1.131), 'D': ('pid', 1.0, 0.0)}   # D = ADRC wo_y 0 = PID-slow zeta 1, ki 0
PLANTS = [('design K1 tau.111 T.08', 1.0, 0.111, 0.08), ('ident floor 0.89/0.16', 0.89, 0.16, 0.0), ('ident closed-loop 0.66/0.40', 0.66, 0.40, 0.0)]

def poles_lateral(law, ki, wn, K, tau, T, wo=1.131):
    n = 4
    c = [(-T) ** k / math.factorial(k) for k in range(2 * n + 1)]
    if T > 0: p, q = pade(c, n); num = np.poly1d(p.coeffs); den = np.poly1d(q.coeffs)
    else: num = np.poly1d([1.]); den = np.poly1d([1.])
    s = np.poly1d([1, 0]); Gn = K * num; Gd = den * np.poly1d([tau, 1])        # G = Gn/Gd (w_cmd -> yaw rate)
    if law == 'pid':   # L = G (kp/s + vb ky/s^2 + vb ki/s^3), kp = 2 z wn, ky = wn^2/vb
        kp = 2 * 1.0 * wn; ky = wn ** 2 / VB
        ch = Gd * s ** 3 + Gn * (kp * s ** 2 + VB * ky * s + VB * ki) if ki > 0 else Gd * s ** 2 + Gn * (kp * s + VB * ky)
    else:              # 1 + L = s(s+2wo)/D + G (wc^2/s^2 + 2 wc/s + wo^2/D),  D = s^2 + 2 wo s + wo^2   (derivation in lateral_design.py)
        Dd = np.poly1d([1, 2 * wo, wo ** 2]); wc = wn
        ch = Gd * s ** 2 * (s * np.poly1d([1, 2 * wo])) + Gn * (wc ** 2 * Dd + 2 * wc * s * Dd + wo ** 2 * s ** 2)
    r = ch.roots; r = r[np.abs(r) < 50]; return r

def tau_slowest(law, ki, wn=0.2262, wo=1.131):
    out = []
    for nm, K, tau, T in PLANTS:
        r = poles_lateral(law, ki, wn, K, tau, T, wo); out.append((-1 / r.real.max(), nm, r[np.argsort(-r.real)][:3]))
    return out

def window(label):
    R = L.load(label); b0, b1 = R['belt']; w0, w1 = b0 + 20.0, b1 - 3.0
    es = R['est']; k = (es[:, 0] >= w0) & (es[:, 0] <= w1); t = es[k, 0]; y = 1e3 * es[k, 2]
    g = np.arange(t[0], t[-1], 0.1); yg = np.array([y[(t >= a) & (t < a + 0.1)].mean() if ((t >= a) & (t < a + 0.1)).any() else np.nan for a in g])
    m = np.isfinite(yg); return g[m] - w0, yg[m], (w0, w1)

def fit_known(t, y, tau):
    e = np.exp(-t / tau); X = np.column_stack([1 - e, e]); b, *_ = np.linalg.lstsq(X, y, rcond=None); return b, X @ b          # (y_inf, y0)

def fit_free(t, y, taus=np.geomspace(1, 300, 120)):
    best = None; prof = []
    for tau in taus:
        b, f = fit_known(t, y, tau); rss = ((y - f) ** 2).sum(); prof.append(rss)
        if best is None or rss < best[0]: best = (rss, tau, b)
    prof = np.array(prof); n = len(y); F = (prof - best[0]) / (best[0] / (n - 3))     # crude profile, ignores autocorrelation
    ok = taus[F < 4.0]; return best[1], best[2], (ok.min(), ok.max())

def block_boot(t, y, model, nb=1000, blk=10.0, seed=1):
    """moving-block bootstrap of the residuals (blocks of blk s) around `model` (callable t, y -> (value, fitted)); returns the percentile 95 % interval of value"""
    rng = np.random.default_rng(seed); v0, f0 = model(t, y); res = y - f0; n = len(y); bl = max(1, int(blk / 0.1)); out = []
    for _ in range(nb):
        idx = []
        while len(idx) < n: s = rng.integers(0, max(1, n - bl)); idx.extend(range(s, min(n, s + bl)))
        out.append(model(t, f0 + res[np.array(idx[:n])])[0])
    return np.percentile(out, [2.5, 97.5])

if __name__ == '__main__':
    txt = []; P = lambda s: (print(s), txt.append(s))
    P('# Closed-loop slowest time constants (simplified lateral loop; tau = -1 / max Re(pole)), s')
    TAU = {}
    for g in 'ABCD':
        law, z, ki = LAW[g]; a = tau_slowest('adrc' if g == 'C' else 'pid', ki if g != 'C' else 0, 0.2262, 1.131)
        TAU[g] = [x[0] for x in a]; P(f'  {g} ({"ADRC wo 1.131" if g == "C" else "ADRC wo 0 = PID-slow z1" if g == "D" else "PID-slow z1 ki " + str(ki)}): ' + ' | '.join(f'{x[1]}: {x[0]:.1f}' for x in a))
    rows = []; res = {}
    P('\n# Per run: EKF y in the analysis window')
    for g, r in RUNS:
        t, y, (w0, w1) = window(f'drift_{g}_{r}'); sl = lambda tt, yy: (np.polyfit(tt, yy, 1)[0] * 60, np.polyval(np.polyfit(tt, yy, 1), tt))
        s0 = sl(t, y)[0]; ci = block_boot(t, y, sl, nb=600); lo, hi = min(TAU[g]), max(TAU[g])
        out = {'run': f'{g}_{r}', 'win_s': round(t[-1], 1), 'mean_mm': y.mean(), 'slope_mm_min': s0, 'slope_lo': ci[0], 'slope_hi': ci[1]}
        for nm, tau in (('short', lo), ('long', hi)):
            b, f = fit_known(t, y, tau); out[f'yinf_tau{nm}'] = b[0]; out[f'y0_tau{nm}'] = b[1]; out[f'tau_{nm}'] = tau
        ci_long = block_boot(t, y, lambda tt, yy: (fit_known(tt, yy, hi)[0][0], fit_known(tt, yy, hi)[1]), nb=600); out['yinf_long_lo'], out['yinf_long_hi'] = ci_long
        tf, bf, (tlo, thi) = fit_free(t, y); out.update(tau_fit=tf, yinf_fit=bf[0], tau_fit_lo=tlo, tau_fit_hi=thi)
        # extrapolation from the linear trend alone: y(end of window) + tau * slope
        yend = np.polyval(np.polyfit(t, y, 1), t[-1]); out['yinf_lin_tau_long'] = yend + hi * s0 / 60
        b, f = fit_known(t, y, hi); e = y - f; ac = np.correlate(e - e.mean(), e - e.mean(), 'full')[len(e) - 1:] / (e.var() * len(e)); z = np.where(ac < 0)[0]; zc = z[0] if len(z) else len(ac)
        tint = 0.1 * (1 + 2 * ac[1:zc].sum()); out['se_mean_mm'] = e.std() * np.sqrt(max(tint, 0.1) / (0.1 * len(e))) ; out['t_int_s'] = tint   # se of the window mean from the integrated autocorrelation time
        rows.append(out); res[(g, r)] = (t, y, out)
        P(f"  {out['run']}  win {out['win_s']:5.1f}s mean {out['mean_mm']:+6.2f} | slope {s0:+6.2f} mm/min [{ci[0]:+.1f}, {ci[1]:+.1f}] | y_inf tau {lo:.1f}s {out['yinf_taushort']:+6.2f}, tau {hi:.1f}s {out['yinf_taulong']:+6.2f} [{ci_long[0]:+.1f}, {ci_long[1]:+.1f}] | free tau {tf:5.1f}s (profile {tlo:.0f}-{thi:.0f}) y_inf {bf[0]:+7.2f}")
    P('\n# Group means (r1, r2) and separation after extrapolation (tau long; run-level block bootstrap, 2000 draws)')
    rng = np.random.default_rng(7)
    def draw(g):   # one bootstrap draw of the group's y_inf (mean of the two runs), tau long
        v = []
        for r in ('r1', 'r2'):
            t, y, o = res[(g, r)]; hi = o['tau_long']; b, f = fit_known(t, y, hi); rr = y - f; bl = 100; idx = []
            while len(idx) < len(y): s = rng.integers(0, max(1, len(y) - bl)); idx.extend(range(s, min(len(y), s + bl)))
            v.append(fit_known(t, f + rr[np.array(idx[:len(y)])], hi)[0][0])
        return np.mean(v)
    D = {g: np.array([draw(g) for _ in range(2000)]) for g in 'ABCD'}
    gm = {g: np.mean([res[(g, r)][2]['yinf_taulong'] for r in ('r1', 'r2')]) for g in 'ABCD'}; gw = {g: np.mean([res[(g, r)][2]['mean_mm'] for r in ('r1', 'r2')]) for g in 'ABCD'}
    for g in 'ABCD': P(f'  {g}: window mean {gw[g]:+.2f}  y_inf {gm[g]:+.2f}  (95 % {np.percentile(D[g], 2.5):+.2f} .. {np.percentile(D[g], 97.5):+.2f})')
    pair = []
    for a, b in [('C', 'A'), ('C', 'D'), ('D', 'A'), ('A', 'B'), ('C', 'B'), ('D', 'B')]:
        d = D[a] - D[b]; lo, hi = np.percentile(d, [2.5, 97.5]); pair.append((a, b, gw[a] - gw[b], gm[a] - gm[b], lo, hi))
        se = lambda g: 0.5 * np.hypot(res[(g, 'r1')][2]['se_mean_mm'], res[(g, 'r2')][2]['se_mean_mm']); zz = (gm[a] - gm[b]) / np.hypot(se(a), se(b)); pair[-1] = pair[-1] + (zz,)
        P(f'  {a} - {b}: autocorrelation-based z {zz:+.1f} (group se {se(a):.2f}, {se(b):.2f} mm) | window mean {gw[a] - gw[b]:+.2f} mm, extrapolated {gm[a] - gm[b]:+.2f} mm  95 % [{lo:+.2f}, {hi:+.2f}]  ' + ('separated' if lo > 0 or hi < 0 else 'NOT separated'))
    with open('drift_extrapolation.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); [w.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in o.items()}) for o in rows]
    with open('drift_extrapolation_pairs.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['a', 'b', 'window_mean_diff_mm', 'extrapolated_diff_mm', 'lo95_bootstrap', 'hi95_bootstrap', 'z_autocorr']); [w.writerow([p[0], p[1]] + [round(x, 3) for x in p[2:]]) for p in pair]
    open('drift_extrapolation.txt', 'w').write('\n'.join(txt) + '\n')
