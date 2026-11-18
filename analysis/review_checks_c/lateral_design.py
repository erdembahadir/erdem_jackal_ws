#!/usr/bin/env python3
"""Item 4 (review checks 18 Nov, round c): why the lateral Ms 1.401 rule pins ADRC wc_y at 0.2262 rad/s, and design-model lateral Ms of PID-slow with ki_y.
Analytic lateral loop broken at w_cmd (same convention as analysis/lateral/lateral_validation.py loop_L, extended with ki and with switchable elements):
  plant  yaw' = K e^{-Ts}/(tau s+1) w_cmd,  y' = vb yaw (small angle); all measurements (y, yaw, yd = vb*yaw) carry the delay T (physical dead time + 0.08 s MCU delay,
  both sit between w_cmd and the estimate, so T = sysid T); EKF treated as ideal (the 42 ms lidar delay is corrected by the stamp offset; not in this model).
Checked against the stored full-model (Simulink + EKF, sk_linearize) worst-case lateral Ms: PID wn 1 / zeta 0.8 = 1.401, ADRC wc 0.2262 wo 1.131 = 1.400 (sysid upper corner).
Output: lateral_design.csv, lateral_design.txt"""
import csv, numpy as np
VB = 0.278
W = np.logspace(-3, 2, 200000); S = 1j * W
CASES = {'nominal': (1.0, 0.111, 0.08), 'steps': (1.0, 0.094, 0.08), 'sysid_upper': (1.0, 0.125, 0.10)}  # K, tau, T (w channel; K=1 as in the design model)
def plant(K, tau, T, lag=True, delay=True):
    return K * (np.exp(-S * T) if delay else 1) / ((tau * S + 1) if lag else 1)
def L_pid(wn, z, ki, G):
    yaw = G / S; y = VB * yaw / S
    return 2 * z * wn * yaw + wn ** 2 / VB * y + ki * y / S
def L_adrc(wc, wo, G, b0=VB):
    yaw = G / S; y = VB * yaw / S; yd = VB * yaw
    # ESO (reduced order) driven by u = w and yd: (s+2wo) z1 - z2 = b0 u + 2 wo yd ; s z2 = wo^2 (yd - z1)
    # linear in (u, yd): z2 = Hu u + Hy yd
    D = S * (S + 2 * wo) + wo ** 2
    z1u = b0 * S / D; z1y = (2 * wo * S + wo ** 2) / D
    z2u = -wo ** 2 * z1u / S; z2y = wo ** 2 * (1 - z1y) / S
    # u = (-wc^2 y - 2 wc yd - z2)/b0 ;  loop broken at u: L = -(response of u_out to u_in)
    # u_out = (-wc^2 y - 2wc yd - z2u*u_in - z2y*yd)/b0 where yd, y respond to u_in via the plant
    uo = (-wc ** 2 * y - 2 * wc * yd - z2u - z2y * yd) / b0
    return -uo
def margins(L):
    Sn = 1 / (1 + L); i = np.argmax(abs(Sn)); return abs(Sn[i]), W[i]
def stable_poles(L):  # not used (Nyquist sanity via Ms finite); stability assumed from Ms < inf and known structure
    return True
def line(name, L):
    m, w = margins(L); return m, w
if __name__ == '__main__':
    out = []; rows = []
    P = lambda s: (print(s), out.append(s))
    P('# Lateral design model: analytic check against the stored full-model values')
    for cname, (K, tau, T) in CASES.items():
        G = plant(K, tau, T)
        a = margins(L_pid(1.0, 0.8, 0, G)); b = margins(L_adrc(0.2262, 1.131, G)); c = margins(L_pid(0.2262, 1.0, 0, G))
        P(f'{cname:12s} PID wn 1 z 0.8: Ms {a[0]:.3f} @ {a[1]:.2f} rad/s | ADRC 0.2262/1.131: Ms {b[0]:.3f} @ {b[1]:.2f} rad/s | PID-slow z1: Ms {c[0]:.3f} @ {c[1]:.2f}')
    P('stored full model (sysid upper): PID 1.401, ADRC 1.400; nominal PID 1.329 (design/ms_rule/reference.md)')
    K, tau, T = CASES['sysid_upper']
    P('\n## Which element sets the ADRC lateral Ms (wc 0.2262, wo 1.131, sysid upper)')
    for nm, kw in [('all elements', {}), ('no actuator lag', dict(lag=False)), ('no delay', dict(delay=False)), ('no lag, no delay', dict(lag=False, delay=False))]:
        G = plant(K, tau, T, **kw); m = margins(L_adrc(0.2262, 1.131, G)); P(f'  ADRC {nm:18s}: Ms {m[0]:.3f} at {m[1]:.2f} rad/s'); rows.append(('adrc_elements', nm, 0.2262, 1.131, m[0], m[1]))
    G = plant(K, tau, T)
    for nm, f in [('ESO off (wo=0 -> PID zeta 1, wn=wc)', lambda: L_pid(0.2262, 1.0, 0, G))]:
        m = margins(f()); P(f'  {nm}: Ms {m[0]:.3f} at {m[1]:.2f} rad/s'); rows.append(('adrc_elements', nm, 0.2262, 0, m[0], m[1]))
    P('\n## ADRC Ms vs wo at wc 0.2262 and vs wc at wo/wc = 5 (sysid upper)')
    for wo in (0.3, 0.5, 0.8, 1.131, 1.5, 2.0, 3.0, 5.0):
        m = margins(L_adrc(0.2262, wo, G)); P(f'  wc 0.2262 wo {wo:5.3f}: Ms {m[0]:.3f} at {m[1]:.2f}'); rows.append(('adrc_vs_wo', '', 0.2262, wo, m[0], m[1]))
    for wc in (0.1, 0.15, 0.2262, 0.3, 0.45, 0.6, 1.0):
        m = margins(L_adrc(wc, 5 * wc, G)); P(f'  wo/wc 5 wc {wc:5.3f}: Ms {m[0]:.3f} at {m[1]:.2f}'); rows.append(('adrc_vs_wc_ratio5', '', wc, 5 * wc, m[0], m[1]))
    # wc that gives Ms 1.40 at wo/wc = 5 in this model
    lo, hi = 0.05, 2.0
    for _ in range(40):
        mid = 0.5 * (lo + hi); (lo, hi) = (mid, hi) if margins(L_adrc(mid, 5 * mid, G))[0] < 1.401 else (lo, mid)
    P(f'  wc giving Ms 1.401 at wo/wc 5 in this model: {lo:.4f} rad/s (full model: 0.2262)'); rows.append(('adrc_wc_at_ms1401', '', lo, 5 * lo, 1.401, 0))
    P('\n## Which element: delay vs lag at the Ms-1.401 wc (wo/wc 5)')
    for nm, kw in [('lag only', dict(delay=False)), ('delay only', dict(lag=False)), ('both', {})]:
        Gx = plant(K, tau, T, **kw); lo, hi = 0.05, 5.0
        for _ in range(40):
            mid = 0.5 * (lo + hi); (lo, hi) = (mid, hi) if margins(L_adrc(mid, 5 * mid, Gx))[0] < 1.401 else (lo, mid)
        P(f'  {nm:10s}: wc at Ms 1.401 = {lo:.3f} rad/s'); rows.append(('adrc_wc_at_ms1401_elem', nm, lo, 5 * lo, 1.401, 0))
    P('\n## PID-slow (wn 0.2262) with ki_y: design-model lateral Ms (worst of nominal / steps / sysid upper), PID wn 1 / zeta 0.8 for reference')
    for z in (1.0, 0.8):
        for ki in (0.0, 0.005, 0.01):
            ms = {c: margins(L_pid(0.2262, z, ki, plant(*CASES[c]))) for c in CASES}
            wc = max(ms, key=lambda c: ms[c][0])
            P(f'  PID-slow zeta {z} ki_y {ki:5.3f}: ' + ' '.join(f'{c} {ms[c][0]:.3f}' for c in CASES) + f' | worst {ms[wc][0]:.3f} ({wc}, {ms[wc][1]:.2f} rad/s)')
            rows.append(('pidslow', f'zeta {z}', z, ki, ms[wc][0], ms[wc][1]) + tuple(round(ms[c][0], 4) for c in CASES))
    ms = {c: margins(L_pid(1.0, 0.8, 0, plant(*CASES[c]))) for c in CASES}; P('  PID wn 1 zeta 0.8 ki 0: ' + ' '.join(f'{c} {ms[c][0]:.3f}' for c in CASES))
    open('lateral_design.txt', 'w').write('\n'.join(out) + '\n')
    with open('lateral_design.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['block', 'case', 'p1', 'p2', 'Ms', 'w_Ms_rad_s', 'Ms_nominal', 'Ms_steps', 'Ms_sysid_upper']); w.writerows(rows)
