#!/usr/bin/env python3
"""How "clean" are the box hits of 13 Nov (normal-mode impacts): per impact and per controller. Appends the section "Clean-ness per impact" to results/box_20261113.md.
Camera = OAK-D robot tag (lateral / along-belt axes from the camera's own motion, see box_20261113.py; roll / pitch only as tilt magnitude); lidar for yaw; IMU orientation for tilt;
controller command = /treadmill/cmd_vel_raw (controller output before the supervisor)."""
import os
import sys
from math import comb

import numpy as np
from scipy.stats import mannwhitneyu

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import box_20261113 as bx  # noqa: E402
import drops  # noqa: E402

W_OSC, W_CMD, W_TILT, W_SET = 10.0, 5.0, 5.0, 15.0
DB_Y, DB_YAW = 3.0, 0.15           # Schmitt dead bands for the zero-crossing counts [mm], [deg]


def med_smooth(t, x, s=0.5):
    n = max(1, int(round(s / np.median(np.diff(t)))))
    return drops._movmed(x, n)


def base_of(t, x, te):
    k = (t >= te - 5) & (t <= te - 1)
    return np.nanmedian(x[k])


def crossings(x, db):
    """Number of sign changes of x with a Schmitt trigger of +-db."""
    state, n = 0, 0
    for v in x:
        if v > db and state <= 0:
            n += 1 if state == -1 else 0; state = 1
        elif v < -db and state >= 0:
            n += 1 if state == 1 else 0; state = -1
    return n


def series_dev(t, x, te, s=0.5):
    xs = med_smooth(t, x, s)
    return xs - base_of(t, xs, te)


def settle(t, dev, te, end, tol=5.0):
    w = (t >= te) & (t <= end)
    if w.sum() < 3:
        return np.nan
    ex = np.abs(dev[w]) >= tol
    if not ex.any():
        return 0.0
    if ex[-1]:
        return np.nan                                  # not settled inside the window (censored)
    return float(t[w][np.where(ex)[0][-1] + 1] - te)


def impact_metrics(R, te, nxt, u, v, bt, fault_t):
    M = {}
    end_set = te + W_SET if nxt is None else min(te + W_SET, nxt - 0.5)
    M['win_set'] = end_set - te
    # camera lateral / along (axes u, v of the camera's horizontal motion)
    tc = R['cam_t']; C = R['cam']
    al, la = C[:, :2] @ u, C[:, :2] @ v
    dal, dla = series_dev(tc, al, te), series_dev(tc, la, te)
    w = (tc >= te + 0.3) & (tc <= te + W_OSC)
    M['cam_lat_pk'] = float(dla[(tc >= te) & (tc <= te + W_OSC)][np.abs(dla[(tc >= te) & (tc <= te + W_OSC)]).argmax()])
    M['cam_lat_p2p'] = float(np.ptp(dla[w]))
    M['cam_lat_zc'] = crossings(dla[w], DB_Y)
    M['cam_along_pk'] = float(dal[(tc >= te) & (tc <= te + W_OSC)][np.abs(dal[(tc >= te) & (tc <= te + W_OSC)]).argmax()])
    M['cam_set_x'] = settle(tc, dal, te, end_set); M['cam_set_y'] = settle(tc, dla, te, end_set)
    # lidar lateral / x as a cross-check, and yaw
    tl, L = R['lid_t'], R['lid']
    dly, dlx, dlw = series_dev(tl, L[:, 1], te), series_dev(tl, L[:, 0], te), series_dev(tl, L[:, 2], te)
    wl = (tl >= te + 0.3) & (tl <= te + W_OSC); wa = (tl >= te) & (tl <= te + W_OSC)
    M['lid_lat_p2p'] = float(np.ptp(dly[wl])); M['lid_lat_zc'] = crossings(dly[wl], DB_Y)
    M['lid_set_x'] = settle(tl, dlx, te, end_set); M['lid_set_y'] = settle(tl, dly, te, end_set)
    M['yaw_pk'] = float(dlw[wa][np.abs(dlw[wa]).argmax()]); M['yaw_p2p'] = float(np.ptp(dlw[wl])); M['yaw_zc'] = crossings(dlw[wl], DB_YAW)
    # tilt: camera roll / pitch magnitude, IMU orientation roll / pitch magnitude, in [te - 0.5, te + 5]
    wt = (tc >= te - 0.5) & (tc <= te + W_TILT)
    Dr = np.column_stack([series_dev(tc, R['cam_rp'][:, 0], te), series_dev(tc, R['cam_rp'][:, 1], te)])
    M['cam_tilt'] = float(np.hypot(Dr[wt, 0], Dr[wt, 1]).max())
    ti = R['imu_t']; wi = (ti >= te - 0.5) & (ti <= te + W_TILT)
    Di = np.column_stack([series_dev(ti, R['imu_rp'][:, 0], te), series_dev(ti, R['imu_rp'][:, 1], te)])
    M['imu_tilt'] = float(np.hypot(Di[wi, 0], Di[wi, 1]).max())
    # commands: deviation from the pre-hit median, 5 s after the hit
    tcmd = R['cmd_t']; wc = (tcmd >= te) & (tcmd <= te + W_CMD)
    for k, nm in ((0, 'v'), (1, 'w')):
        dv = R['cmd'][:, k] - base_of(tcmd, R['cmd'][:, k], te)
        M[f'{nm}_pk'] = float(np.abs(dv[wc]).max()); M[f'{nm}_rms'] = float(np.sqrt(np.mean(dv[wc] ** 2)))
    M['barrier'] = any(te - 1 <= t <= te + W_OSC for t in bt)
    M['fault'] = any(te - 1 <= t <= te + W_OSC for t in fault_t)
    return M


def fisher_two_sided(a_yes, a_n, b_yes, b_n):
    """Exact two-sided Fisher test (sum of tables with probability <= the observed one)."""
    tot_yes = a_yes + b_yes; N = a_n + b_n
    pr = lambda k: comb(a_n, k) * comb(b_n, tot_yes - k) / comb(N, tot_yes)
    p0 = pr(a_yes)
    return sum(pr(k) for k in range(max(0, tot_yes - b_n), min(a_n, tot_yes) + 1) if pr(k) <= p0 + 1e-12)


METRICS = [('cam_lat_pk', 'lateral peak, camera [mm]', '{:+.0f}'), ('cam_lat_p2p', 'lateral peak-to-peak 0.3-10 s, camera [mm]', '{:.0f}'),
           ('cam_lat_zc', 'y zero-crossings in 10 s, camera', '{:.0f}'), ('lid_lat_zc', 'y zero-crossings in 10 s, lidar', '{:.0f}'),
           ('yaw_pk', 'yaw peak, lidar [deg]', '{:+.2f}'), ('yaw_p2p', 'yaw peak-to-peak 0.3-10 s, lidar [deg]', '{:.2f}'), ('yaw_zc', 'yaw zero-crossings in 10 s, lidar', '{:.0f}'),
           ('cam_tilt', 'tilt (roll+pitch magnitude) peak, camera [deg]', '{:.1f}'), ('imu_tilt', 'tilt peak, IMU orientation [deg]', '{:.1f}'),
           ('v_pk', 'v_cmd peak deviation 5 s [m/s]', '{:.3f}'), ('v_rms', 'v_cmd RMS deviation 5 s [m/s]', '{:.3f}'),
           ('w_pk', 'w_cmd peak 5 s [rad/s]', '{:.3f}'), ('w_rms', 'w_cmd RMS 5 s [rad/s]', '{:.3f}'),
           ('cam_set_x', 'settling to 5 mm, x (along belt), camera [s] (nan = not settled)', '{:.1f}'),
           ('cam_set_y', 'settling to 5 mm, y (lateral), camera [s]', '{:.1f}'),
           ('lid_set_x', 'settling to 5 mm, x, lidar [s]', '{:.1f}'), ('lid_set_y', 'settling to 5 mm, y, lidar [s]', '{:.1f}')]


READING = """
### Plain reading with the current n (ADRC 6 impacts in 2 runs, PID 3 in 2 runs, SMC 1 in 1 run; hits only 4 / 2 / 1)

**Clear (consistent in every ADRC impact against every PID / SMC impact; with 4 against 3 hits the best possible exact p is 0.057, so "p = 0.06" means complete separation):**
- **Commands during and after the hit:** ADRC w_cmd peak 0.010 rad/s (0.008-0.013) against 0.10-0.15 for PID / SMC, RMS 0.006 against 0.04-0.06: about 10-20x quieter. v_cmd peak deviation 0.125 against 0.18-0.47 m/s,
  RMS 0.055 against 0.07-0.15. This is the mechanism of the "clean" impression: the ADRC hardly steers.
- **Lateral excursion (camera):** peak -13 mm (-14 .. -13) against -20 / -18, peak-to-peak 18 mm against 30. **Yaw (lidar):** peak-to-peak 1.3 deg against 2.5-3.4.
- **Faults:** none of ADRC's 6 impacts led to a fault / hold / estop within 10 s, 3 of 4 PID / SMC impacts did (fault_track: the lateral barrier tripped the estop). Fisher exact 0/6 against 3/4: p = 0.033 (hits only 0/4 against 3/3: p = 0.029).
  **But** the impacts of one run are not independent; at the level of runs it is 0 of 2 ADRC runs against 3 of 3 PID / SMC runs (Fisher p = 0.10), and the normal-mode filter keeps only impacts before a run's first fault.

**Not different (or not shown):**
- **Barrier yes/no:** ADRC 5 of 6, PID + SMC 4 of 4 (p = 1.0). ADRC also touches the lateral barrier (side_right, y about -27 mm in the quick-look); it just does not escalate to a fault.
- **Oscillation count:** y zero-crossings after the hit (camera) 1 / 1-2 / 1 and yaw 2 / 2 / 3: no difference. The hit is one pulse followed by a slow return, not a ringing in any of them.
- **Tilt:** 5.5 vs 5.4 vs 5.6 deg (camera), 6.4 vs 5.6 vs 6.2 (IMU): the box lifts the robot equally, as it should. Not a controller property.
- **Settling to 5 mm:** y (camera) ADRC 3.3 s [0 .. 11] against 6.6 / 4.3 s: not separable (p 0.11). **x: the ADRC is not cleaner, if anything slower** (not within 5 mm inside the window in 4 of 6 impacts, 3 of 4 hits; PID 1 of 3, SMC 1 of 1),
  consistent with its low x bandwidth (wc 0.044) and with your remark that peak along-belt x is not where it shows: along-belt peaks are similar (ADRC 41-64 mm, PID 47 and 125, SMC 36).

**Caveats:** n = 10 impacts in 5 runs, one SMC impact (SMC is no comparison); the two small first impacts (d about 11 mm) are 3 of the 10 and flatter ADRC's all-impact means, hence the hits-only table; several metrics share one mechanism (w_cmd, yaw, lateral move together),
so they are one finding, not five; the tests ignore the clustering by run; camera axes come from the camera's own motion (frame unverified), the camera roll / pitch only as a tilt magnitude, the camera yaw is not used.
"""


def main():
    rows = []
    for lab in bx.RUNS:
        R = bx.load(lab, -0.002)
        u, v, ru, rv = bx.axes_from_motion(R)
        imp = [e[0] for e in drops.imu_events(R['imu_t'], R['az'])]
        imp = [x for x in imp if R['belt'][0] + 10 <= x <= R['belt'][1] - 8]
        bt = [t for t, m in R['ev'] if m.startswith('barrier')]
        fault_t = [t for t, m in R['ev'] if m.split(',')[0] in ('hold', 'estop', 'fault_track', 'fault_walk', 'fault_stopped')]
        for i, te in enumerate(imp):
            nxt = imp[i + 1] if i + 1 < len(imp) else None
            k = (R['sup_t'] >= te - 2) & (R['sup_t'] <= te)
            normal = sorted(set(R['sup'][k])) == ['normal'] and not any(f < te for f in fault_t)
            if not normal:
                continue
            M = impact_metrics(R, te, nxt, u, v, bt, fault_t)
            mc = bx.window_peaks(R['cam_t'], R['cam'], te, nxt, u=u, v=v)
            M.update(run=lab, ctrl=lab.split('_')[1], te=te, d=mc['d'])
            rows.append(M)
    out = ['\n## Clean-ness per impact (normal-mode impacts; added 13 Nov evening)\n',
           'Per impact (window 10 s after the hit unless the next impact comes first: `win` = settling window [s], up to 15 s or the next impact - 0.5 s). Camera = lateral / along-belt axes '
           'from the camera\'s own motion (valid: scale only); yaw from the lidar (the camera yaw is not trusted); tilt = sqrt(roll^2 + pitch^2) of the deviation from the 5-1 s before, camera '
           'and IMU orientation; v_cmd / w_cmd = `/treadmill/cmd_vel_raw`, deviation from the pre-hit median. Zero crossings: Schmitt trigger +-3 mm (y) / +-0.15 deg (yaw) on the 0.5 s median, 0.3-10 s after the hit. '
           'Settling: last time outside 5 mm, nan = not inside 5 mm at the end of the window.\n',
           '| run | t [s] | d [mm] | barrier / fault in 10 s | lat peak | lat p2p | y zc cam / lidar | yaw pk / p2p / zc | tilt cam / IMU [deg] | v pk / rms | w pk / rms | settle x / y cam [s] | settle x / y lidar | win |',
           '|---|---:|---:|---|---:|---:|---|---|---|---|---|---|---|---:|']
    f = lambda x, fm='{:.1f}': 'n/s' if (isinstance(x, float) and np.isnan(x)) else fm.format(x)
    for M in rows:
        out.append(f'| {M["run"]} | {M["te"]:.1f} | {M["d"]:.0f} | {"B" if M["barrier"] else "-"}{"F" if M["fault"] else ""} | {M["cam_lat_pk"]:+.0f} | {M["cam_lat_p2p"]:.0f} | {M["cam_lat_zc"]} / {M["lid_lat_zc"]} | '
                   f'{M["yaw_pk"]:+.2f} / {M["yaw_p2p"]:.2f} / {M["yaw_zc"]} | {M["cam_tilt"]:.1f} / {M["imu_tilt"]:.1f} | {M["v_pk"]:.3f} / {M["v_rms"]:.3f} | {M["w_pk"]:.3f} / {M["w_rms"]:.3f} | '
                   f'{f(M["cam_set_x"])} / {f(M["cam_set_y"])} | {f(M["lid_set_x"])} / {f(M["lid_set_y"])} | {M["win_set"]:.0f} |')
    out.append('\nB = barrier event within [-1, +10] s of the impact, F = fault / hold / estop event. n/s = not settled.\n')
    sel = {'all normal-mode impacts': rows, 'hits only (camera d >= 30 mm: the box under the wheel; drops the small first impacts, 2 ADRC and 1 PID)': [r for r in rows if r['d'] >= 30]}
    for title, rr in sel.items():
        out.append(f'\n### Per controller: {title}\n')
        n = {c: sum(1 for r in rr if r['ctrl'] == c) for c in ('adrc', 'pid', 'smc')}
        out.append(f'n impacts: ADRC {n["adrc"]}, PID {n["pid"]}, SMC {n["smc"]}. Cells: mean [min .. max]; Mann-Whitney exact two-sided p, ADRC against PID+SMC (nan settling counted as the window length).\n')
        out.append('| metric | ADRC | PID | SMC | p (ADRC vs PID+SMC) |')
        out.append('|---|---|---|---|---:|')
        for key, name, fm in METRICS:
            cell = {}
            vals = {}
            for c in ('adrc', 'pid', 'smc'):
                x = np.array([r[key] if not np.isnan(r[key]) else r['win_set'] for r in rr if r['ctrl'] == c], float) if key.endswith(('set_x', 'set_y')) else \
                    np.array([r[key] for r in rr if r['ctrl'] == c], float)
                vals[c] = x
                ns = sum(1 for r in rr if r['ctrl'] == c and isinstance(r[key], float) and np.isnan(r[key])) if key.endswith(('set_x', 'set_y')) else 0
                cell[c] = '-' if len(x) == 0 else f'{fm.format(x.mean())} [{fm.format(x.min())} .. {fm.format(x.max())}]' + (f' ({ns} n/s)' if ns else '')
            other = np.concatenate([vals['pid'], vals['smc']])
            pv = float('nan')
            if len(vals['adrc']) >= 2 and len(other) >= 2:
                a = np.abs(vals['adrc']) if key in ('cam_lat_pk', 'yaw_pk') else vals['adrc']
                b = np.abs(other) if key in ('cam_lat_pk', 'yaw_pk') else other
                pv = float(mannwhitneyu(a, b, alternative='two-sided', method='exact').pvalue)
            out.append(f'| {name} | {cell["adrc"]} | {cell["pid"]} | {cell["smc"]} | {pv:.2f} |')
        # Fisher
        for lab_, key in (('barrier OR fault in 10 s', None), ('fault (fault_* / hold / estop) in 10 s', 'fault'), ('barrier in 10 s', 'barrier')):
            def flag(r):
                return (r['barrier'] or r['fault']) if key is None else r[key]
            a = [flag(r) for r in rr if r['ctrl'] == 'adrc']; b = [flag(r) for r in rr if r['ctrl'] != 'adrc']
            if a and b:
                out.append(f'\nFisher exact, {lab_}: ADRC {sum(a)}/{len(a)} against PID+SMC {sum(b)}/{len(b)}: two-sided p = {fisher_two_sided(sum(a), len(a), sum(b), len(b)):.3f}')
    out.append(READING)
    path = os.path.join(HERE, 'results', 'box_20261113.md')
    txt = open(path).read()
    i = txt.find('\n## Clean-ness per impact')
    if i >= 0:
        txt = txt[:i]
    open(path, 'w').write(txt.rstrip('\n') + '\n' + '\n'.join(out) + '\n')
    print('\n'.join(out))


if __name__ == '__main__':
    main()
