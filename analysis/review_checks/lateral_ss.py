#!/usr/bin/env python3
"""Item 5 (review round 18 Nov, second): lateral steady state of the PID and ADRC laws against the logs. Consistency check, not a proof.

Model (small angles): y' = vb*yaw + dy (dy: unmatched lateral velocity [m/s]); yaw' = w + dpsi (dpsi: matched yaw-rate bias [rad/s]).
PID law (pid_law.hpp): w = -kpsi*eyaw - ky*ey - I_y, kpsi = 2 zeta wn, ky = wn^2 / vb.
  steady state y' = 0 -> yaw_ss = -dy/vb; yaw' = 0 -> w = -dpsi:   -kpsi*(-dy/vb) - ky*y + dpsi = 0  ->  y_ss = (dpsi + kpsi*dy/vb)/ky
  = vb*dpsi/wn^2 + 2*zeta*dy/wn.  With the lateral integral (ki_y > 0): y_ss = 0 (I_y absorbs the bias), independent of dpsi and dy.
ADRC lateral law (adrc_law.hpp): plant y'' = b0 w + f_y (b0 = vb), ESO on yd = vb*sin(yaw) (kinematic: yd = vb*yaw, it does not contain dy),
  w = (-wc^2 ey - 2 wc yd - z2)/b0.  Steady state: ESO e = 0 and z1' = 0 -> z2 = -b0*w; w = -dpsi -> z2 = b0*dpsi (matched dpsi is cancelled);
  inserted: b0 w = -wc^2 y - 2 wc yd + b0 w  ->  y_ss = -2 yd/wc,  yd = vb*yaw_ss = -dy  ->  y_ss = 2*dy/wc.  Independent of dpsi; unmatched dy is not cancelled.
  (The same dy term as the PID's with zeta 1, wn = wc: 2*dy/wc.)
Per run, over the steady window of steady_lateral_windows.csv (belt start + 12 s .. 2 s before the first disturbance): means of ey, eyaw, w_cmd, gyro, v_b_hat, control_debug
i_y (ADRC: z2l, the ESO's disturbance estimate; PID: the lateral integral), and
  dpsi_cmd = -k*mean(w_cmd) with k = 1 (the true yaw rate has zero mean in a bounded steady window; k = plant gain, 0.66-1 in the fits),
  dpsi_eso = z2l / b0 (ADRC).
Needs ROS 2 (rosbag2_py) and the robot_copy bags: python3 lateral_ss.py"""
import csv
import os
import sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lateral'))
sys.path.insert(0, os.path.join(HERE, '..', 'robot_bringup'))
import lat_common as L   # noqa: E402
import quicklook as q    # noqa: E402

PARAMS = {'pid': dict(wn=1.0, zeta=0.8), 'pidbase': dict(wn=1.0, zeta=0.8), 'smc': dict(wn=1.0, zeta=0.8),   # lateral law of the SMC = PID's (robot profile, 13 Nov)
          'pidslow': dict(wn=0.2262, zeta=1.0), 'adrc': dict(wc=0.2262, wo=1.131)}


def run_stats(row):
    R = L.load(row['label'])
    d, _, t0, _ = q.read(R['path'])
    db = d['/treadmill/control_debug']
    t = np.array([tt - t0 for tt, _ in db])
    f = lambda a: np.array([getattr(m, a) for _, m in db])
    b0t = R['belt'][0]
    k = (t >= b0t + float(row['win_start_s'])) & (t <= b0t + float(row['win_end_s'])) & (f('mode') == 'run' if False else True)
    mode = np.array([m.mode for _, m in db])
    k &= (mode == 'run')
    ey, eyaw, wc, vb, iy = f('ey')[k], f('eyaw')[k], f('w_cmd')[k], f('v_b_hat')[k], f('i_y')[k]
    py, pyaw = f('p_y')[k], f('p_yaw')[k]
    g = R['gyro']; kg = (g[:, 0] >= b0t + float(row['win_start_s'])) & (g[:, 0] <= b0t + float(row['win_end_s']))
    return dict(n=int(k.sum()), ey_mm=1e3 * ey.mean(), eyaw_mrad=1e3 * eyaw.mean(), w_cmd_mrads=1e3 * wc.mean(), gyro_mrads=1e3 * g[kg, 1].mean(),
                vb=vb.mean(), iy=iy.mean(), py=py.mean(), pyaw=pyaw.mean(), z2l_over_b0_mrads=1e3 * iy.mean() / max(vb.mean(), 0.25))


def main():
    rows = [r for r in csv.DictReader(open(os.path.join(HERE, 'steady_lateral_windows.csv'))) if r['kind'] in ('box', 'protocol', 'fast')]
    out = []
    for r in rows:
        try:
            s = run_stats(r)
        except Exception as e:   # noqa: BLE001
            print(r['label'], 'skipped:', e); continue
        c = r['controller']; P = PARAMS[c]; vb = s['vb']
        s.update(label=r['label'], controller=c, kind=r['kind'], y_obs_mm=float(r['y_mean_mm']))
        s['dpsi_cmd_mrads'] = -s['w_cmd_mrads']                       # k = 1
        if c == 'adrc':
            s['dpsi_eso_mrads'] = s['z2l_over_b0_mrads']
            s['y_pred_dy0_mm'] = 0.0                                   # matched dpsi cancelled
            s['dy_from_y_mms'] = s['y_obs_mm'] * P['wc'] / 2   # dy = y_ss*wc/2 [mm/s] (y in mm)
        else:
            ky = P['wn'] ** 2 / vb; kpsi = 2 * P['zeta'] * P['wn']
            # law check: logged mean w_fb against the law evaluated at the logged mean errors
            s['w_law_mrads'] = -1e3 * (kpsi * s['eyaw_mrad'] * 1e-3 + ky * s['ey_mm'] * 1e-3) - 1e3 * s['iy'] * 0
            s['y_pred_dy0_mm'] = 1e3 * s['dpsi_cmd_mrads'] * 1e-3 / ky   # dy = 0
            # dy that closes y_obs = (dpsi + kpsi*dy/vb)/ky with dpsi = dpsi_cmd (k = 1): dy = (ky*y_obs - dpsi)*vb/kpsi   [mm/s]
            s['dy_from_y_mms'] = 1e3 * (ky * 1e-3 * s['y_obs_mm'] - 1e-3 * s['dpsi_cmd_mrads']) * vb / kpsi if c in ('pid', 'pidbase', 'pidslow') else float('nan')
            if c == 'smc': s['w_law_mrads'] = float('nan'); s['y_pred_dy0_mm'] = float('nan')   # SMC lateral law is not this one (w_law does not reproduce w_cmd)
        out.append(s)
    keys = ['label', 'controller', 'kind', 'n', 'vb', 'y_obs_mm', 'ey_mm', 'eyaw_mrad', 'w_cmd_mrads', 'w_law_mrads', 'gyro_mrads', 'dpsi_cmd_mrads', 'dpsi_eso_mrads',
            'y_pred_dy0_mm', 'dy_from_y_mms']
    with open(os.path.join(HERE, 'lateral_ss.csv'), 'w') as f:
        w = csv.writer(f); w.writerow(keys)
        for s in out: w.writerow([f"{s[k]:.4g}" if isinstance(s.get(k), float) else s.get(k, '') for k in keys])
    for s in out:
        print(f"{s['label']:24s} {s['controller']:8s} vb {s['vb']:.3f} y_obs {s['y_obs_mm']:+6.2f} mm  w_cmd {s['w_cmd_mrads']:+7.3f} mrad/s  gyro {s['gyro_mrads']:+7.3f}  "
              f"dpsi_cmd {s['dpsi_cmd_mrads']:+7.3f}" + (f"  dpsi_eso {s['dpsi_eso_mrads']:+7.3f}" if 'dpsi_eso_mrads' in s else f"  y_pred(dy=0) {s['y_pred_dy0_mm']:+7.2f} mm  w_law {s['w_law_mrads']:+7.3f}  dy_needed {s['dy_from_y_mms']:+6.2f} mm/s"))


if __name__ == '__main__':
    main()
