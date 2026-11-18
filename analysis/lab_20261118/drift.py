#!/usr/bin/env python3
"""Item 3: lateral drift test 18 Nov (belt 1.0 km/h console, no boxes). Per run, steady window = belt start + 20 s .. belt stop - 3 s (FTMS):
mean y vs oscillation (detrended sd, dominant spectral line 0.02-0.5 Hz amplitude / frequency, linear trend), from the EKF estimate, from the raw lidar poses and from the camera
(tag 0, mapped to the lidar frame with the cal_static3 similarity fit, cal3_fit.py; tag poses by tagcam.py). dpsi, dy and the predicted steady offset
y_ss = (dpsi + kpsi*dy/vb)/ky (PID: kpsi = 2 zeta wn, ky = wn^2/vb), y_ss = 2*dy/wc (ADRC, ESO on; matched dpsi cancelled), ESO off (wo = 0): y_ss = vb*dpsi/(k*wc^2) + 2*dy/wc.
dy = -vb*mean(yaw) (yaw' = 0 -> y' = 0 -> yaw_ss = -dy/vb); dpsi = -k*mean(w_cmd) (k = plant gain; 1.0 and 0.45 shown)."""
import csv, json, os, sys
import numpy as np
sys.path.insert(0, '../lateral'); sys.path.insert(0, '../robot_bringup')
import lat_common as L, quicklook as q
OFF = -0.015
RUNS = [('A', 'r1', 'pid', 0.2262, 1.0, 0.0), ('C', 'r1', 'adrc', 0.2262, 1.0, 1.131), ('B', 'r1', 'pid', 0.2262, 1.0, 0.01), ('D', 'r1', 'adrc', 0.2262, 1.0, 0.0),
        ('A', 'r2', 'pid', 0.2262, 1.0, 0.0), ('C', 'r2', 'adrc', 0.2262, 1.0, 1.131), ('B', 'r2', 'pid', 0.2262, 1.0, 0.01), ('D', 'r2', 'adrc', 0.2262, 1.0, 0.0)]
MAP = json.load(open('data/cal3_map.json'))


def cam_map(P):
    uv = (P - np.array(MAP['Cm'])) @ np.array(MAP['V']).T * np.array([1, MAP['refl']])
    return MAP['s'] * (uv - np.array(MAP['am'])) @ np.array(MAP['R']).T + np.array(MAP['bm'])


def stats(t, y):
    """mean, linear trend [per s], detrended sd, dominant line (f, amplitude) 0.02-0.5 Hz, in the units of y"""
    k = np.isfinite(y); t, y = t[k], y[k]
    p = np.polyfit(t - t.mean(), y, 1); r = y - np.polyval(p, t - t.mean())
    g = np.arange(t[0], t[-1], 0.1); rg = np.interp(g, t, r) * np.hanning(len(g)); n = 8 * len(g)
    F = np.fft.rfft(rg, n); f = np.fft.rfftfreq(n, 0.1); a = 2 * np.abs(F) / np.hanning(len(g)).sum()
    m = (f >= 0.02) & (f <= 0.5); i = np.argmax(a[m]); return y.mean(), p[0], r.std(), f[m][i], a[m][i]


def run(grp, rep, ctrl, wn, z, ki):
    lab = f'drift_{grp}_{rep}'
    R = L.load(lab); d, _, t0, _ = q.read(R['path'])
    b0, b1 = R['belt']; w0, w1 = b0 + 20.0, b1 - 3.0
    es = R['est']; k = (es[:, 0] >= w0) & (es[:, 0] <= w1)
    db = d['/treadmill/control_debug']; td = np.array([t - t0 for t, _ in db]); f = lambda a: np.array([getattr(m, a) for _, m in db])
    kd = (td >= w0) & (td <= w1) & (np.array([m.mode for _, m in db]) == 'run')
    lid = R['lid']; kl = (lid[:, 0] >= w0) & (lid[:, 0] <= w1)
    o = dict(label=lab, ctrl=ctrl, win_s=round(w1 - w0, 1), t_win=(round(w0, 1), round(w1, 1)))
    o['est'] = stats(es[k, 0], 1e3 * es[k, 2]); o['lidar'] = stats(lid[kl, 0], 1e3 * lid[kl, 2]); o['n_lidar'] = int(kl.sum())
    o['yaw_est_deg'] = np.degrees(es[k, 3].mean()); o['yaw_lidar_deg'] = np.degrees(lid[kl, 3].mean()); o['x_est_mm'] = 1e3 * es[k, 1].mean()
    vb = f('v_b_hat')[kd].mean(); wcm = f('w_cmd')[kd].mean(); iy = f('i_y')[kd].mean(); o.update(vb=vb, w_cmd_mrads=1e3 * wcm, i_y=iy, gyro_mrads=1e3 * np.mean([m.angular_velocity.z for _, m in d['/j100_0948/sensors/imu_0/data']][0:0] or [np.nan]))
    g = np.array([(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec - t0, m.angular_velocity.z) for _, m in d['/j100_0948/sensors/imu_0/data']]); kg = (g[:, 0] >= w0) & (g[:, 0] <= w1)
    o['gyro_mrads'] = 1e3 * g[kg, 1].mean()
    yaw = es[k, 3].mean(); dy = -vb * yaw; o['dy_mms'] = 1e3 * dy
    cp = f'data/drift_{grp}_{rep}_oakd_tagcam.csv'
    o['cam'] = None
    if os.path.isfile(cp):
        r = list(csv.DictReader(open(cp))); tc = np.array([float(x['t_wall_s']) for x in r]) + OFF - t0
        P = np.array([[float(x[f't0_t{a}_m']) for a in 'xyz'] for x in r]) * 1e3; P3 = np.array([[float(x[f't3_t{a}_m']) for a in 'xyz'] for x in r]) * 1e3
        kc = (tc >= w0) & (tc <= w1) & np.isfinite(P[:, 0]); M = cam_map(P[kc]); o['cam'] = stats(tc[kc], M[:, 1]); o['cam_x_mm'] = M[:, 0].mean(); o['n_cam'] = int(kc.sum()); o['tag3_med'] = np.nanmedian(P3[(tc >= w0) & (tc <= w1)], 0)
        # camera - lidar y difference (same interval)
        yl = np.interp(tc[kc], lid[:, 0], 1e3 * lid[:, 2]); o['cam_minus_lidar_y'] = float(np.mean(M[:, 1] - yl))
    ky = wn ** 2 / vb; kpsi = 2 * z * wn
    for kk in (1.0, 0.45):
        dpsi = -kk * wcm
        if ctrl == 'pid':
            pred = 1e3 * ((dpsi + kpsi * dy / vb) / ky) if ki == 0 else 0.0
        else:
            pred = 1e3 * (2 * dy / wn) if ki > 0 else 1e3 * (vb * dpsi / (kk * wn ** 2) + 2 * dy / wn)
        o[f'dpsi_k{kk}'] = 1e3 * dpsi; o[f'pred_k{kk}'] = pred
    if ctrl == 'adrc' and ki > 0: o['dpsi_eso_mrads'] = 1e3 * iy / max(vb, 0.25)
    return o


if __name__ == '__main__':
    out = []
    for r in RUNS:
        o = run(*r); out.append(o)
        e, l, c = o['est'], o['lidar'], o['cam']
        print(f"{o['label']:11s} win {o['win_s']:5.1f}s | EKF y mean {e[0]:+6.2f} trend {e[1]*60:+5.2f} mm/min sd {e[2]:.2f} line {e[3]:.3f} Hz {e[4]:.2f} mm | lidar mean {l[0]:+6.2f} sd {l[2]:.2f} line {l[3]:.3f} Hz {l[4]:.2f} (n {o['n_lidar']})"
              + (f" | cam mean {c[0]:+6.2f} sd {c[2]:.2f} line {c[3]:.3f} Hz {c[4]:.2f} cam-lidar {o['cam_minus_lidar_y']:+.2f}" if c else ' | cam none'))
        print(f"            yaw {o['yaw_est_deg']:+.3f} deg (lidar {o['yaw_lidar_deg']:+.3f}) gyro {o['gyro_mrads']:+.3f} mrad/s w_cmd {o['w_cmd_mrads']:+.3f} mrad/s i_y {o['i_y']:+.4f} vb {o['vb']:.3f} | dy {o['dy_mms']:+.3f} mm/s dpsi(k=1) {o['dpsi_k1.0']:+.3f} (k=.45) {o['dpsi_k0.45']:+.3f} mrad/s"
              + (f" dpsi_ESO {o['dpsi_eso_mrads']:+.3f}" if 'dpsi_eso_mrads' in o else '') + f" | predicted y_ss k=1 {o['pred_k1.0']:+.2f} k=.45 {o['pred_k0.45']:+.2f} mm", flush=True)
    import pickle; pickle.dump(out, open('data/drift_results.pkl', 'wb'))
