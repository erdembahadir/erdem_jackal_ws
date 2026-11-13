#!/usr/bin/env python3
"""Belt speed and belt loop length from the belt tag (ID 3) in an OAK-D recording. OFFLINE, PC only, recorded data only: never an input to the
estimator, controller or supervisor (no ROS, no network).

    python3 belt_tag.py ~/erdem_jackal_data/ground_truth/belt_loop_oakd [--tag-id 3] [--nominal 0.278]

Source of the tag track: the belt_ columns of tag_pose_treadmill.csv in the folder (treadmill frame, x along the belt) if present, else the
tag is detected in video.mjpeg and its centre in the camera frame is projected on the principal direction of its motion (units m).
Method:
- a PASS = a run of consecutive frames with the tag found (gaps up to 0.2 s bridged, at least --min-pass s long);
- speed: straight-line fit of the along-belt position over each pass (metric, from the pose, no loop length needed); also a 1 s sliding
  speed series written to belt_speed.csv (t_wall_s, speed_m_s) beside the recording;
- constant speed: passes whose speed is within --tol (3 %) of the median speed;
- loop length: the crossing time of a fixed line in the view (the median pass-centre position) gives one time per pass; the time between
  consecutive passes at constant speed is the loop period T (a missed pass, T about 2 x the median, is divided by the integer number of
  revolutions); loop length = speed x T per period, reported as mean +- std over the periods.
Stopwatch fallback: analysis/lab_20261113/belt_loop.py.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def passes(t, s, gap=0.2, min_len=0.5):
    """[(i0, i1)] index ranges of found-runs (finite s), gaps <= gap bridged, at least min_len s long."""
    ok = np.isfinite(s)
    idx = np.where(ok)[0]
    out = []
    if not len(idx):
        return out
    a = idx[0]; prev = idx[0]
    for i in idx[1:]:
        if t[i] - t[prev] > gap:
            if t[prev] - t[a] >= min_len:
                out.append((a, prev))
            a = i
        prev = i
    if t[prev] - t[a] >= min_len:
        out.append((a, prev))
    return out


def analyse(t, s, gap=0.2, min_len=0.5, tol=0.03):
    """t [s], s along-belt position [m] (NaN = tag not found). Returns a dict (speeds, crossing times, periods, loop lengths)."""
    P = passes(t, s, gap, min_len)
    if len(P) < 2:
        raise ValueError(f'{len(P)} pass(es) of the belt tag found: need at least 2 (record longer, check the tag is visible)')
    fits = []
    for a, b in P:
        k = np.isfinite(s[a:b + 1])
        tt, ss = t[a:b + 1][k], s[a:b + 1][k]
        c = np.polyfit(tt - tt[0], ss, 1)
        res = ss - np.polyval(c, tt - tt[0])
        fits.append({'t0': tt[0], 't1': tt[-1], 'v': c[0], 'b': c[1], 'rms': float(np.sqrt(np.mean(res ** 2))), 'mid': float(np.mean(ss)), 'n': int(k.sum())})
    sign = np.sign(np.median([f['v'] for f in fits])) or 1.0
    for f in fits:
        f['speed'] = sign * f['v']
    vmed = float(np.median([f['speed'] for f in fits]))
    const = [abs(f['speed'] - vmed) <= tol * abs(vmed) for f in fits]
    s_ref = float(np.median([f['mid'] for f in fits]))
    for f in fits:                                        # time the fit crosses the fixed line (inside or just outside the pass)
        f['t_cross'] = f['t0'] + (s_ref - f['b']) / f['v']
    periods = []
    Tmed = float(np.median(np.diff([f['t_cross'] for f in fits])))
    for i in range(len(fits) - 1):
        if not (const[i] and const[i + 1]):
            continue
        T = fits[i + 1]['t_cross'] - fits[i]['t_cross']
        n = max(1, int(round(T / Tmed)))
        v = 0.5 * (fits[i]['speed'] + fits[i + 1]['speed'])
        periods.append({'i': i, 'T': T, 'revs': n, 'loop_m': v * T / n, 'v': v})
    L = np.array([p['loop_m'] for p in periods])
    return {'passes': fits, 'speed_med': vmed, 'speed_std': float(np.std([f['speed'] for f, c in zip(fits, const) if c])) if any(const) else float('nan'),
            'const': const, 'periods': periods, 's_ref': s_ref,
            'loop_mean': float(L.mean()) if len(L) else float('nan'), 'loop_std': float(L.std(ddof=1)) if len(L) > 1 else float('nan')}


def sliding_speed(t, s, win=1.0):
    """(t_mid, speed) from straight-line fits over `win` s windows with the tag found (sign as the median motion)."""
    out = []
    ok = np.isfinite(s)
    i0 = 0
    n = len(t)
    step = max(1, int(round(win / 2 / max(np.median(np.diff(t)), 1e-6))))
    for i in range(0, n, step):
        j = np.searchsorted(t, t[i] + win)
        k = ok[i:j]
        if k.sum() >= 0.6 * (j - i) and j - i > 10:
            c = np.polyfit(t[i:j][k] - t[i], s[i:j][k], 1)
            out.append((0.5 * (t[i] + t[min(j, n) - 1]), c[0]))
    return np.array(out)


def load_track(d, tag_id, tag_size):
    """(t_wall, s [m]) of the belt tag from tag_pose_treadmill.csv, else from the video."""
    p = os.path.join(d, 'tag_pose_treadmill.csv')
    if os.path.isfile(p):
        rows = list(csv.DictReader(open(p)))
        if rows and 'belt_x_mm' in rows[0]:
            t = np.array([float(r['t_wall_s']) for r in rows])
            s = np.array([1e-3 * float(r['belt_x_mm']) if r['belt_found'] == '1' else np.nan for r in rows])
            if np.isfinite(s).sum() > 20:
                return t, s, 'tag_pose_treadmill.csv (treadmill frame x)'
    import multiprocessing as mp
    import robot_tag as rt
    import tagpose as tp
    rows = list(csv.DictReader(open(os.path.join(d, 'frames.csv'))))
    tw = np.array([float(r['t_wall_s']) for r in rows])
    cal = json.load(open(os.path.join(d, 'intrinsics.json')))
    offs = rt.frame_offsets(os.path.join(d, 'video.mjpeg'))
    n = min(len(offs) - 1, len(rows))
    raw = open(os.path.join(d, 'video.mjpeg'), 'rb').read()
    tasks = [(k, 0.0, raw[offs[k]:offs[k + 1]]) for k in range(n)]
    ctx = mp.get_context('spawn')
    with ctx.Pool(max(1, (os.cpu_count() or 2) // 2), initializer=tp.worker_init, initargs=(cal['K'], cal['dist'], tag_size, [tag_id], None)) as pool:
        res = pool.map(tp.worker_task, tasks, chunksize=16)
    P = np.full((n, 3), np.nan)
    for k, (_, _, o) in enumerate(res):
        if tag_id in o:
            P[k] = o[tag_id][1]
    ok = np.isfinite(P).all(1)
    if ok.sum() < 20:
        raise SystemExit(f'belt tag ID {tag_id} found in only {int(ok.sum())} frames')
    c0 = np.median(P[ok], axis=0)
    u = np.linalg.svd(P[ok] - c0, full_matrices=False)[2][0]
    s = np.full(n, np.nan); s[ok] = (P[ok] - c0) @ u
    return tw[:n], s, f'video, camera frame projected on the motion direction [{u[0]:+.2f} {u[1]:+.2f} {u[2]:+.2f}]'


def report(R, nominal=None):
    L = [f'belt tag: {len(R["passes"])} passes, speed (median of the passes) {R["speed_med"]:.4f} m/s = {3.6 * R["speed_med"]:.3f} km/h, '
         f'std over constant-speed passes {R["speed_std"]:.4f} m/s ({100 * R["speed_std"] / R["speed_med"]:.2f} %)']
    if nominal:
        L.append(f'  console setting {nominal:.3f} m/s: measured / nominal = {R["speed_med"] / nominal:.4f}')
    L.append('  pass   t0 [s]   duration [s]  speed [m/s]  straight-line rms [mm]  constant-speed')
    t00 = R['passes'][0]['t0']
    for i, (f, c) in enumerate(zip(R['passes'], R['const'])):
        L.append(f'  {i + 1:4d}  {f["t0"] - t00:7.2f}  {f["t1"] - f["t0"]:11.2f}  {f["speed"]:11.4f}  {1e3 * f["rms"]:21.2f}  {"yes" if c else "NO (excluded)"}')
    for p in R['periods']:
        L.append(f'  period between passes {p["i"] + 1} and {p["i"] + 2}: {p["T"]:.3f} s ({p["revs"]} rev) x {p["v"]:.4f} m/s -> loop {p["loop_m"]:.4f} m')
    if R['periods']:
        L.append(f'BELT LOOP LENGTH {R["loop_mean"]:.4f} m (std {R["loop_std"]:.4f} m, {len(R["periods"])} periods; the speed scale of the tag pose enters 1:1)')
    else:
        L.append('no loop length: fewer than 2 consecutive constant-speed passes (hold the speed constant, record longer); stopwatch fallback belt_loop.py')
    return L


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dir')
    ap.add_argument('--tag-id', type=int, default=3); ap.add_argument('--tag-size', type=float, default=0.100)
    ap.add_argument('--nominal', type=float, default=None, help='console belt speed [m/s] for the ratio (1.0 km/h = 0.278)')
    ap.add_argument('--min-pass', type=float, default=0.5); ap.add_argument('--tol', type=float, default=0.03)
    a = ap.parse_args(argv)
    d = os.path.expanduser(a.dir)
    t, s, src = load_track(d, a.tag_id, a.tag_size)
    print(f'{os.path.basename(d.rstrip("/"))}: tag ID {a.tag_id} from {src}; found in {100 * np.isfinite(s).mean():.1f} % of {len(t)} frames')
    R = analyse(t, s, min_len=a.min_pass, tol=a.tol)
    print('\n'.join(report(R, a.nominal)))
    sp = sliding_speed(t, s)
    if len(sp):
        with open(os.path.join(d, 'belt_speed.csv'), 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['t_wall_s', 'speed_m_s']); w.writerows([[f'{x:.4f}', f'{abs(v):.5f}'] for x, v in sp])
        print(f'sliding 1 s speed series -> {os.path.join(d, "belt_speed.csv")} ({len(sp)} points)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
