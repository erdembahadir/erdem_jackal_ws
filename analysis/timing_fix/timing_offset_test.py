#!/usr/bin/env python3
"""Timing test on the floor: lag of each sensor time line behind the velocity command, from a sysid linear_steps bag that also
recorded the raw XT32 cloud (sysid ... -p extra_topics:="['sensors/lidar3d_0/points']").  Run before and after the timing fix.

  python3 timing_offset_test.py <bag> --label before                       # -> <out>/timing_<label>.json + .txt
  python3 timing_offset_test.py <bag> --label after --compare <out>/timing_before.json
  python3 timing_offset_test.py <belt run bag> --lidar pose                # belt runs: /treadmill/lidar_pose (28 Oct method)
  python3 timing_offset_test.py --synthetic 0.14                           # self-check: lidar stamps 0.14 s early

Lags (L > 0: the second signal is later; all with the same zero-phase band-pass):
  cmd->wheel, cmd->imu, cmd->lidar(point), cmd->lidar(stamp), wheel->lidar(point), wheel->lidar(stamp), imu->lidar(point)
  lidar(point): pose time-tagged with the mean per-point time of the matched points (what the pose really describes);
  lidar(stamp): the header stamp (first packet of the frame), which the localizer copies and the EKF uses.
Effective lag (measurement only): lidar_time_offset_floor = -lag(wheel->lidar(stamp)), the effective lag between wheel-derived
and lidar-derived motion in the convention of the EKF parameter lidar_time_offset (analysis/lab_20261028/estimate_lidar_offset.py:
a pose stamped t describes wheel time t + offset).  With correct stamps this is ~ +0.05 s (mid-scan), not 0.  It is printed as a
measurement; in the Nov 2026 belt campaign the EKF keeps 0.19 s whatever this gives (lab sheets, section 0).

Criteria (each printed PASS / FAIL):
  Q  quality: corr(cmd->wheel) and corr(wheel->lidar) >= 0.90 overall; >= 4 motion windows; robust spread (1.4826 x MAD) of
     the per-window wheel->lidar(stamp) lags <= 0.02 s.  Without Q the run is INCONCLUSIVE (repeat the steps).
  C  causality: cmd->wheel, cmd->imu and cmd->lidar(point) >= -0.010 s (no sensor can see the motion before the command).
  S  lidar stamp sanity (raw clouds): first point - stamp within +-2 ms, last point - stamp 0.095..0.105 s, cloud age
     (bag receive - stamp) 0.095..0.130 s, |frame interval mean - 0.1| <= 1 ms.
  GATE  G = lag(cmd->lidar(point)) - lag(cmd->wheel):
     |G| <= 0.03 s  -> lidar and wheels agree on the floor: the lidar stamps are right; the 0.14 s of the belt data is not a lidar
                       clock error (PTP would change the stamps by only milliseconds).  Do not apply PTP for timing reasons.
     G < -0.03 s and C fails for the lidar -> the lidar time line is early: the lidar chain is wrong -> apply the source fix.
     G < -0.03 s, C passes -> undetermined from the lags alone (an early lidar smaller than the actuator delay does not break
                       causality).  Receive-time stamping (S PASS, driver use_timestamp_type 1) puts the lidar on the PC clock
                       within ~3 ms, so then the wheel (MCU) line is late: not fixable at the source; keep the EKF offset.
     G > +0.03 s -> the lidar is late (driver backlog?): look at the cloud age and the driver CPU before anything else.
  After the fix (--compare): A  |delta lag(cmd->lidar(point))| reported; the stamps must stay on the PC clock: cloud age
     0.095..0.130 s (a 37 s age = PTP UTC/TAI offset, see PTP_PLAN.md), frame interval std <= 2 ms.
  Pure-delay check (information): delay from the wheel->lidar(point) cross-spectrum phase at 0.3-2.5 Hz (coherence >= 0.8);
     spread <= 0.03 s -> behaves like a pure time offset.
  SOURCE FIX (campaign gate, Nov 2026): OPEN only for a clear, frequency-independent offset of the lidar time line: Q PASS, G < -0.03 s
     with cmd->lidar(point) < -0.010 s, and the pure-delay check present and PASS.  Even then PTP / the driver change also need
     the lab's confirmation of the driver file in the owner's ~/colcon_ws.  Anything else: CLOSED (no PTP, no driver change).
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import timing_core as tc  # noqa: E402


def analyse(d, windows=None):
    """windows: optional list of (a, b) seconds from the bag's first command / wheel message (belt runs: steady parts)."""
    res = {'notes': []}
    cmd, wh, im = d['cmd'], d['wheel'], d['imu']
    if len(cmd) < 50 or len(wh) < 50:
        raise SystemExit('the bag needs platform/cmd_vel and platform/joint_states (a sysid run)')
    t0, t1 = max(cmd[0, 0], wh[0, 0]) + 0.5, min(cmd[-1, 0] + 2.0, wh[-1, 0]) - 0.5
    sig = {'cmd': (cmd[:, 0], cmd[:, 1]), 'wheel': (wh[:, 0], wh[:, 1])}
    if len(im) > 50:
        ti, vi, lab = tc.imu_speed(im[:, 0], im[:, 1], im[:, 2], wh[:, 0], wh[:, 1])
        sig['imu'] = (ti, vi)
        res['imu_axis'] = lab
    if d.get('scans'):
        od = tc.lidar_odometry_2d(d['scans'])
        if len(od) > 20:
            res['scan_match'] = {'scans': len(od), 'inlier_median': float(np.median(od[1:, 5])), 'rms_median': float(np.median(od[1:, 6]))}
            v_st = tc.path_speed(od[:, 0], od[:, 2], od[:, 3])
            ok = np.isfinite(od[:, 1])
            v_pt = tc.path_speed(od[ok, 1], od[ok, 2], od[ok, 3])
            sgn = np.sign(np.corrcoef(np.interp(od[:, 0], wh[:, 0], wh[:, 1]), v_st)[0, 1]) or 1.0
            sig['lidar_stamp'] = (od[:, 0], sgn * v_st)
            if ok.sum() > 20:
                sig['lidar_point'] = (od[ok, 1], sgn * v_pt)
            res['notes'].append('lidar from the raw cloud (2D scan matching)')
    elif len(d.get('pose', [])) > 20:
        p = d['pose']
        # belt frame x (forward): lab-frame dx/dt = v_wheel - v_belt, so its fluctuation follows the wheel speed with sign +
        sig['lidar_stamp'] = (p[:, 0], np.gradient(p[:, 1], p[:, 0]))
        res['notes'].append('lidar from /treadmill/lidar_pose (header stamp only; no point times)')
    pairs = [('cmd', 'wheel'), ('cmd', 'imu'), ('cmd', 'lidar_point'), ('cmd', 'lidar_stamp'), ('wheel', 'lidar_point'),
             ('wheel', 'lidar_stamp'), ('imu', 'lidar_point'), ('wheel', 'imu')]
    T0 = min(cmd[0, 0], wh[0, 0])
    if windows:
        wins = [(T0 + a, T0 + b) for a, b in windows]
        res['notes'].append('windows ' + ', '.join(f'{a:g}-{b:g}' for a, b in windows) + ' s; overall lags = median over windows')
    else:
        wins = tc.motion_windows(cmd[:, 0], cmd[:, 1])
    res['lags'] = {}
    for a, b in pairs:
        if a in sig and b in sig:
            if windows:
                lc = [tc.lag(*sig[a], *sig[b], w0, w1) for w0, w1 in wins]
                L, c = float(np.nanmedian([x[0] for x in lc])), float(np.nanmedian([x[1] for x in lc]))
            else:
                L, c = tc.lag(*sig[a], *sig[b], t0, t1)
            res['lags'][f'{a}->{b}'] = {'lag': L, 'corr': c}
    # per window: wheel -> lidar(stamp)
    res['windows'] = []
    if 'lidar_stamp' in sig:
        for a, b in wins:
            a, b = max(a, t0), min(b, t1)
            if b - a < 3.0 and not windows:
                continue
            L, c = tc.lag(*sig['wheel'], *sig['lidar_stamp'], a, b)
            Lp = tc.lag(*sig['wheel'], *sig['lidar_point'], a, b)[0] if 'lidar_point' in sig else np.nan
            res['windows'].append({'t0': a - t0, 't1': b - t0, 'wheel->lidar_stamp': L, 'corr': c, 'wheel->lidar_point': Lp})
    if 'lidar_point' in sig:
        res['phase_delay_wheel_lidar_point'] = tc.phase_delay(*sig['wheel'], *sig['lidar_point'], t0, t1)
    if 'lidar_stamp' in res['lags'].get('wheel->lidar_stamp', {}) or 'wheel->lidar_stamp' in res['lags']:
        res['lidar_time_offset_floor'] = -res['lags']['wheel->lidar_stamp']['lag']
    if 'cloud_check' in d:
        res['cloud_check'] = d['cloud_check']
    return res


def criteria(res, before=None):
    L = res['lags']
    g = lambda k, f='lag': L.get(k, {}).get(f, np.nan)  # noqa: E731
    out = {}
    wl = [w['wheel->lidar_stamp'] for w in res['windows'] if np.isfinite(w['wheel->lidar_stamp'])]
    spread = 1.4826 * float(np.median(np.abs(np.array(wl) - np.median(wl)))) if len(wl) >= 2 else np.nan   # robust (MAD) spread
    lid_key = 'wheel->lidar_point' if 'wheel->lidar_point' in L else 'wheel->lidar_stamp'
    out['Q'] = (g('cmd->wheel', 'corr') >= 0.9 and g(lid_key, 'corr') >= 0.9 and len(wl) >= 4 and spread <= 0.02,
                f'corr cmd->wheel {g("cmd->wheel", "corr"):.2f}, {lid_key} {g(lid_key, "corr"):.2f}; windows {len(wl)}; '
                f'robust spread {spread:.3f} s')
    cs = {k: g(k) for k in ('cmd->wheel', 'cmd->imu', 'cmd->lidar_point') if k in L}
    out['C'] = (all(v >= -0.010 for v in cs.values()) and len(cs) > 0, ', '.join(f'{k} {v:+.3f}' for k, v in cs.items()))
    cc = res.get('cloud_check')
    if cc:
        ok = (abs(cc['first_point_minus_stamp']) <= 0.002 and 0.095 <= cc['last_point_minus_stamp'] <= 0.105
              and 0.095 <= cc['age_median'] <= 0.130 and abs(cc['frame_interval_mean'] - 0.1) <= 0.001)
        out['S'] = (ok, f'first pt {1e3 * cc["first_point_minus_stamp"]:+.1f} ms, last pt {1e3 * cc["last_point_minus_stamp"]:.1f} ms, '
                        f'age {1e3 * cc["age_median"]:.1f} ms (p95 {1e3 * cc["age_p95"]:.1f}), frame interval '
                        f'{1e3 * cc["frame_interval_mean"]:.2f} +- {1e3 * cc["frame_interval_std"]:.2f} ms')
    if 'cmd->lidar_point' in L:
        G = g('cmd->lidar_point') - g('cmd->wheel')
        if abs(G) <= 0.03:
            verdict = ('lidar and wheels agree: lidar stamps are right; the effective lag seen on the belt is not a lidar clock '
                       'error -> no PTP for timing')
        elif G < -0.03 and g('cmd->lidar_point') < -0.010:
            verdict = 'lidar time line EARLY (before the command): the lidar chain is wrong -> apply the source fix'
        elif G < -0.03:
            verdict = ('lidar earlier than the wheels; the data alone cannot say which line is wrong. Driver in receive-time mode '
                       'and S PASS -> the lidar is on the PC clock (+-3 ms), so the wheel/MCU line is late: no source fix, keep the '
                       'EKF offset. Otherwise -> apply the lidar source fix and re-test')
        else:
            verdict = 'lidar LATE: check the cloud age and the driver CPU first'
        out['GATE'] = (abs(G) <= 0.03, f'G = {G:+.3f} s: {verdict}')
    pdl = [x for x in res.get('phase_delay_wheel_lidar_point', []) if x[1] >= 0.8]
    if len(pdl) >= 2:
        ds = [x[2] for x in pdl]
        out['pure_delay (info)'] = (max(ds) - min(ds) <= 0.03, ', '.join(f'{f:.1f} Hz {1e3 * dl:+.0f} ms' for f, _, dl in pdl))
    if before is not None:
        bl = before['lags'].get('cmd->lidar_point', {}).get('lag', np.nan)
        dl = g('cmd->lidar_point') - bl
        ok = bool(cc) and 0.095 <= cc['age_median'] <= 0.130 and cc['frame_interval_std'] <= 0.002
        out['A'] = (ok, f'delta lag(cmd->lidar_point) {dl:+.4f} s; effective lag before {before.get("lidar_time_offset_floor", np.nan):+.3f}'
                        f' -> after {res.get("lidar_time_offset_floor", np.nan):+.3f} s')
    return out


def source_fix_gate(res, crit):
    """Campaign gate (Nov 2026): (open, text).  Open only for a clear, frequency-independent offset of the lidar time line."""
    L = res['lags']
    why = []
    if not crit.get('Q', (False,))[0]:
        why.append('Q not PASS')
    if 'cmd->lidar_point' not in L or 'cmd->wheel' not in L:
        why.append('no lidar point lag')
    else:
        G = L['cmd->lidar_point']['lag'] - L['cmd->wheel']['lag']
        if abs(G) <= 0.03:
            why.append(f'no clear offset, G {G:+.3f} s')
        elif not (G < -0.03 and L['cmd->lidar_point']['lag'] < -0.010):
            why.append(f'G {G:+.3f} s, but the lidar is not ahead of the command (cmd->lidar_point '
                       f'{L["cmd->lidar_point"]["lag"]:+.3f} s >= -0.010): not a lidar-source error, PTP / driver cannot fix it')
    pd = crit.get('pure_delay (info)')
    if pd is None:
        why.append('pure-delay check missing (too little coherence): frequency independence not shown')
    elif not pd[0]:
        why.append('delay depends on frequency (pure-delay check FAIL)')
    if why:
        return False, 'CLOSED: no PTP, no driver change today (' + '; '.join(why) + ')'
    return True, ('OPEN only if the lab confirms the driver file in the owner\'s ~/colcon_ws (T1 R2); without that confirmation: '
                  'CLOSED, no PTP, no driver change')


def report(res, crit, label):
    lines = [f'timing test ({label})']
    for n in res['notes']:
        lines.append(f'  {n}')
    if 'imu_axis' in res:
        lines.append(f'  IMU forward axis {res["imu_axis"]}')
    if 'scan_match' in res:
        s = res['scan_match']
        lines.append(f'  scan matching: {s["scans"]} scans, inlier fraction median {s["inlier_median"]:.2f}, rms {1e3 * s["rms_median"]:.1f} mm')
    lines.append('  lags [s] (L > 0: second later), correlation:')
    for k, v in res['lags'].items():
        lines.append(f'    {k:24s} {v["lag"]:+.3f}  ({v["corr"]:.2f})')
    if res['windows']:
        lines.append('  per window wheel->lidar(stamp) / (point): ' + ', '.join(
            f'{w["wheel->lidar_stamp"]:+.3f}/{w["wheel->lidar_point"]:+.3f}' for w in res['windows']))
    if 'lidar_time_offset_floor' in res:
        lines.append(f'  effective lag wheel->lidar (EKF convention) from this run: {res["lidar_time_offset_floor"]:+.3f} s  '
                     '(measurement only; the EKF keeps lidar_time_offset 0.19 s for the belt runs of this campaign)')
    for k, (ok, txt) in crit.items():
        lines.append(f'  {k:18s} {"PASS" if ok else "FAIL"}  {txt}')
    if 'GATE' in crit:
        lines.append(f'  SOURCE FIX (campaign gate): {source_fix_gate(res, crit)[1]}')
    if 'Q' in crit and not crit['Q'][0]:
        lines.append('  RESULT: INCONCLUSIVE (quality) - repeat the steps')
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?')
    ap.add_argument('--label', default='run')
    ap.add_argument('--lidar', choices=['cloud', 'pose', 'none'], default='cloud')
    ap.add_argument('--ns', default='j100_0948')
    ap.add_argument('--compare', help='JSON of the run before the fix')
    ap.add_argument('--out', default='~/erdem_jackal_data/timing_fix')
    ap.add_argument('--windows', nargs='+', help='A:B seconds from the bag start (first command / wheel message); belt runs')
    ap.add_argument('--synthetic', type=float, default=None, help='self-check with lidar stamps this many seconds early')
    a = ap.parse_args()
    if a.synthetic is not None:
        import synth
        d = synth.make_run(lidar_stamp_error=a.synthetic)
        a.label = f'synthetic_{a.synthetic:+.3f}'
    else:
        if not a.bag:
            ap.error('bag or --synthetic')
        d = tc.read_bag(a.bag, a.ns, a.lidar)
    res = analyse(d, [tuple(float(x) for x in w.split(':')) for w in a.windows] if a.windows else None)
    before = json.load(open(os.path.expanduser(a.compare))) if a.compare else None
    crit = criteria(res, before)
    txt = report(res, crit, a.label)
    print(txt)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    res['criteria'] = {k: {'pass': bool(v[0]), 'detail': v[1]} for k, v in crit.items()}
    res['bag'] = a.bag
    with open(os.path.join(out, f'timing_{a.label}.json'), 'w') as f:
        json.dump(res, f, indent=1, default=float)
    with open(os.path.join(out, f'timing_{a.label}.txt'), 'w') as f:
        f.write(txt + '\n')
    print(f'written {out}/timing_{a.label}.json / .txt')


if __name__ == '__main__':
    main()
