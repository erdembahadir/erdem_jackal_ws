#!/usr/bin/env python3
"""Does the belt speed change when the robot accelerates?  Offline, PC only (OAK-D belt speed + robot bag).

    python3 belt_interaction.py <robot bag> --belt-speed <dir>/tag_speed.csv          # report -> stdout (+ --out <file>)
    python3 belt_interaction.py --synthetic 0.02                                       # self-check, known coupling

Why: the 0.19 s in the EKF is an effective lag between wheel-derived and lidar-derived motion, measured on the belt. Part of
it may be belt dynamics (the robot pushes a compliant belt whose motor speed loop reacts). If the belt surface slows down or
speeds up when the robot accelerates, the OAK-D tag speed shows it, independently of the robot's sensors.

Inputs:
- belt speed: `tag_speed.csv` from `belt_video ... --bag <robot bag>` (columns t_bag_s, speed_raw_m_s, speed_m_s; t_bag_s is
  already on the bag time line). The raw column is used (speed_m_s is a 0.5 s average, which would hide fast changes);
  --smoothed uses speed_m_s.
- robot acceleration: wheel speed from `<ns>/platform/joint_states` (mean wheel velocity x wheel radius, bag receive time),
  differentiated after a 0.1 s average. That is the drive's acceleration against the belt surface: the traction force.

Method (both signals on a 50 Hz grid, the same high-pass, moving average of --hp seconds subtracted):
- belt-speed deviation dv = hp(v_belt); robot acceleration a = hp(dv_wheel/dt);
- both then low-passed alike (0.2 s moving average), so the lag is not biased;
- cross-correlation of a and dv over lags +-0.6 s: peak correlation, its lag (L > 0: the belt follows the robot), gain dv/a
  [mm/s per m/s^2] at that lag;
- per segment: `belt start` (the belt's own ramp; there the robot follows the belt, so the belt LEADS: L < 0 is expected and is
  not an interaction), `steady` (belt at speed: the x steps, the belt-speed changes the robot causes), `all`;
- `steady, events`: the steady segment within [-1, +3] s of each acceleration event (the verdict uses this one, so long quiet
  stretches do not dilute the correlation);
- per acceleration event in the steady segment (|a| > 0.15 m/s^2 peaks, >= 1.5 s apart): peak-to-peak dv in [t - 0.3, t + 1.0] s
  against the noise = median peak-to-peak dv of 1.3 s windows in quiet parts (1.5 s mean |a| < 0.05 m/s^2).
Verdict (`steady, events`): INTERACTION if |corr| >= 0.5 and the median event dv >= 2 x the noise; NONE if |corr| < 0.4 and the
median event dv < 1.5 x the noise; else UNCLEAR; INCONCLUSIVE with fewer than 2 events or 10 s of steady data.
The lag is relative to the video-bag alignment: with the belt-start alignment of belt_video it includes the estimate's lag at
the belt start (see belt_video's printout); with frame timestamps and chrony it is a few ms.
"""
import argparse
import csv
import os
import sys

import numpy as np

FS = 50.0
WHEEL_R = 0.098                     # [m] platform wheel radius (diff_4wd.yaml), as in quicklook.py
NS = '/j100_0948'
VB_DETECT = 0.05                    # [m/s] belt start, as belt_video / the protocol timer
START_S = 6.0                       # [s] belt-start segment length after the detection
A_EVENT, A_QUIET = 0.15, 0.05        # [m/s^2]
LP_S = 0.2                          # [s] common low-pass (moving average) of both signals


def movavg(x, n):
    n = max(1, int(n))
    if n == 1:
        return x.copy()
    k = np.ones(n) / n
    pad = np.pad(x, (n // 2, n - 1 - n // 2), mode='edge')
    return np.convolve(pad, k, 'valid')


def xcorr(a, b, max_lag_n):
    """Normalised cross-correlation r(L) = corr(a(t), b(t + L)), L in samples; returns lags, r."""
    a = a - a.mean(); b = b - b.mean()
    sa, sb = a.std(), b.std()
    lags = np.arange(-max_lag_n, max_lag_n + 1)
    r = np.full(len(lags), np.nan)
    if sa < 1e-12 or sb < 1e-12:
        return lags, r
    n = len(a)
    for i, L in enumerate(lags):
        if L >= 0:
            x, y = a[:n - L], b[L:]
        else:
            x, y = a[-L:], b[:n + L]
        if len(x) > 10:
            r[i] = np.mean((x - x.mean()) * (y - y.mean())) / (x.std() * y.std() + 1e-15)
    return lags, r


def seg_stats(t, a, dv, k, max_lag_s=0.6):
    """Peak correlation, lag, gain for the samples k (boolean mask, assumed mostly contiguous)."""
    if k.sum() < FS * 5:
        return None
    lags, r = xcorr(a[k], dv[k], int(max_lag_s * FS))
    if np.all(np.isnan(r)):
        return {'n_s': k.sum() / FS, 'corr': np.nan, 'lag_s': np.nan, 'gain': np.nan}
    i = int(np.nanargmax(np.abs(r)))
    L = lags[i]
    aa, bb = a[k], dv[k]
    x, y = (aa[:len(aa) - L], bb[L:]) if L >= 0 else (aa[-L:], bb[:len(bb) + L])
    gain = float(np.dot(x, y) / max(np.dot(x, x), 1e-12))
    return {'n_s': k.sum() / FS, 'corr': float(r[i]), 'lag_s': L / FS, 'gain': gain}


def analyse(t_w, v_w, t_b, v_b, hp_s=2.0):
    """t_w, v_w: robot wheel speed [m/s]; t_b, v_b: belt surface speed [m/s]; same time line [s]."""
    t_b = np.asarray(t_b, float); v_b = np.asarray(v_b, float)
    ok = np.isfinite(t_b) & np.isfinite(v_b)
    t_b, v_b = t_b[ok], v_b[ok]
    t0, t1 = max(t_w[0], t_b[0]), min(t_w[-1], t_b[-1])
    res = {'notes': []}
    if t1 - t0 < 15:
        res['notes'].append(f'overlap of bag and belt-speed series only {t1 - t0:.1f} s (check the alignment / t_bag_s column)')
        res['verdict'] = 'INCONCLUSIVE'
        return res
    t = np.arange(t0, t1, 1 / FS)
    vw = movavg(np.interp(t, t_w, v_w), 0.1 * FS)
    vb = np.interp(t, t_b, v_b)
    acc = np.gradient(vw, t)
    a = movavg(acc - movavg(acc, hp_s * FS), LP_S * FS)
    dv = movavg(vb - movavg(vb, hp_s * FS), LP_S * FS)
    on = np.nonzero(movavg(vb, 0.5 * FS) > VB_DETECT)[0]
    if len(on) == 0:
        res['notes'].append('the belt never runs in the overlap')
        res['verdict'] = 'INCONCLUSIVE'
        return res
    tb0 = t[on[0]]
    vref = np.median(vb[on])
    run = movavg(vb, 0.5 * FS) > 0.8 * vref
    stop_i = np.nonzero(run & (t > tb0 + START_S))[0]
    tb1 = t[stop_i[-1]] if len(stop_i) else t1
    edge = hp_s                                     # leave the high-pass edge effects out
    k_start = (t >= tb0 - 1.0) & (t < tb0 + START_S)
    k_steady = (t >= tb0 + START_S + edge / 2) & (t <= tb1 - edge / 2) & run
    res.update(belt_start_s=float(tb0), belt_end_s=float(tb1), belt_speed=float(vref))
    res['segments'] = {'belt start': seg_stats(t, a, dv, k_start), 'steady': seg_stats(t, a, dv, k_steady),
                       'all': seg_stats(t, a, dv, (t >= tb0 - 1.0) & (t <= tb1))}
    quiet = k_steady & (movavg(np.abs(a), 1.5 * FS) < A_QUIET)
    nw = int(1.3 * FS)                              # same length as an event window
    qpp = [dv[j:j + nw].max() - dv[j:j + nw].min() for j in range(0, len(t) - nw, nw // 2) if quiet[j:j + nw].all()]
    noise = float(np.median(qpp)) if len(qpp) >= 3 else float('nan')
    res['noise_mm_s'] = 1e3 * noise
    ev = []
    idx = np.nonzero(k_steady & (np.abs(a) > A_EVENT))[0]
    last = -1e9
    for i in idx:                                   # strongest sample of each burst, bursts >= 1.5 s apart
        if t[i] - last < 1.5:
            if abs(a[i]) > abs(a[ev[-1][0]]):
                ev[-1] = (i,)
            continue
        ev.append((i,)); last = t[i]
    events = []
    for (i,) in ev:
        w = (t >= t[i] - 0.3) & (t <= t[i] + 1.0)
        events.append({'t_s': float(t[i]), 'a': float(a[i]), 'dv_pp_mm_s': 1e3 * float(dv[w].max() - dv[w].min())})
    res['events'] = events
    kev = np.zeros_like(k_steady)
    for e in events:
        kev |= (t >= e['t_s'] - 1.0) & (t <= e['t_s'] + 3.0)
    res['segments']['steady, events'] = seg_stats(t, a, dv, kev & k_steady)
    st = res['segments']['steady, events']
    if st is None or res['segments']['steady'] is None or res['segments']['steady']['n_s'] < 10 or len(events) < 2 or not np.isfinite(noise):
        res['verdict'] = 'INCONCLUSIVE'
        res['notes'].append('needs >= 10 s of steady belt with >= 2 acceleration events (the x steps) and quiet parts')
        return res
    med = float(np.median([e['dv_pp_mm_s'] for e in events]))
    res['event_dv_median_mm_s'] = med
    ratio = med / max(1e3 * noise, 1e-9)
    c = abs(st['corr'])
    if c >= 0.5 and ratio >= 2:
        res['verdict'] = 'INTERACTION'
    elif c < 0.4 and ratio < 1.5:
        res['verdict'] = 'NONE'
    else:
        res['verdict'] = 'UNCLEAR'
    res['event_ratio'] = ratio
    return res


def report(res, label=''):
    L = [f'belt interaction check{" (" + label + ")" if label else ""}: does the belt speed change when the robot accelerates?']
    for n in res['notes']:
        L.append(f'  note: {n}')
    if 'belt_start_s' in res:
        L.append(f'  belt start {res["belt_start_s"]:.1f} s, steady to {res["belt_end_s"]:.1f} s, belt speed {1e3 * res["belt_speed"]:.0f} mm/s')
    for name, s in res.get('segments', {}).items():
        if s is None:
            L.append(f'  {name:15s} too short')
            continue
        L.append(f'  {name:15s} {s["n_s"]:6.1f} s: corr(robot accel, belt-speed deviation) {s["corr"]:+.2f} at lag {s["lag_s"]:+.2f} s '
                 f'(> 0: belt follows robot), gain {1e3 * s["gain"]:+.1f} mm/s per m/s^2')
    if 'noise_mm_s' in res:
        L.append(f'  belt-speed deviation noise (steady, robot quiet, 1.3 s windows): {res["noise_mm_s"]:.2f} mm/s p-p median')
    for e in res.get('events', []):
        L.append(f'    event {e["t_s"]:7.1f} s: robot accel {e["a"]:+.2f} m/s^2, belt-speed deviation {e["dv_pp_mm_s"]:.1f} mm/s p-p')
    L.append('  (belt start: the robot follows the belt, so a negative lag there is the belt driving the robot, not an interaction)')
    extra = ''
    if 'event_ratio' in res:
        extra = f' (steady, events |corr| {abs(res["segments"]["steady, events"]["corr"]):.2f}, event deviation {res["event_ratio"]:.1f} x noise)'
    L.append(f'  RESULT: {res["verdict"]}{extra}')
    return '\n'.join(L)


def read_belt_csv(path, smoothed=False):
    col = 'speed_m_s' if smoothed else 'speed_raw_m_s'
    t, v = [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get('t_bag_s') and r.get(col) not in (None, '', 'nan'):
                t.append(float(r['t_bag_s'])); v.append(float(r[col]))
    if not t:
        sys.exit(f'{path}: no rows with t_bag_s (run belt_video with --bag so the series is on the bag time line)')
    return np.array(t), np.array(v)


def read_wheel(bag, ns=NS):
    import rosbag2_py                                   # only for real bags; the synthetic check needs no ROS
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    topic = f'{ns}/platform/joint_states'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {x.name: x.type for x in r.get_all_topics_and_types()}
    if topic not in types:
        sys.exit(f'{bag}: no {topic}')
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = get_message(types[topic])
    t, v = [], []
    while r.has_next():
        _, data, ts = r.read_next()
        m = deserialize_message(data, cls)
        if len(m.velocity):
            t.append(ts * 1e-9); v.append(WHEEL_R * float(np.mean(m.velocity)))
    return np.array(t), np.array(v)


def synthetic(k=0.02, lag=0.10, seed=0, noise=0.002):
    """Belt start at 10 s (0 -> 0.278 m/s in 2 s), robot follows; x steps at 40 / 60 / 80 / 100 s (wheel-speed pulses).
    Belt deviation = k * robot acceleration, delayed by lag [s], plus noise [m/s].  Returns t_w, v_w, t_b, v_b."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, 130, 1 / FS)
    vb_set = np.clip((t - 10) / 2, 0, 1) * 0.278
    vb_set[t > 120] = 0.278 * np.clip(1 - (t[t > 120] - 120) / 2, 0, 1)
    v_rel = np.zeros_like(t)                            # robot speed over ground, from the x steps (+-50 mm)
    for ts, sgn in ((40, 1), (60, -1), (80, 1), (100, -1)):
        tt = t - ts
        v_rel += sgn * np.where(tt > 0, 0.05 * (tt / 0.25 ** 2) * np.exp(-tt / 0.25), 0.0)
    v_w = movavg(vb_set, 0.3 * FS) + v_rel              # wheel speed = belt speed (lagged follow) + motion over ground
    a_r = np.gradient(v_w, t)
    dvb = k * np.interp(t - lag, t, a_r)
    v_b = vb_set + dvb + noise * rng.normal(size=len(t))
    v_w = v_w + 0.001 * rng.normal(size=len(t))
    tb = np.arange(0, 130, 1 / 60.0)                    # camera at 60 fps
    return t, v_w, tb, np.interp(tb, t, v_b)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?')
    ap.add_argument('--belt-speed', help='tag_speed.csv from belt_video --bag (t_bag_s column)')
    ap.add_argument('--smoothed', action='store_true', help='use speed_m_s (0.5 s average) instead of speed_raw_m_s')
    ap.add_argument('--hp', type=float, default=2.0, help='high-pass moving-average length [s] (default 2)')
    ap.add_argument('--ns', default=NS)
    ap.add_argument('--out', help='also write the report here')
    ap.add_argument('--synthetic', type=float, default=None, metavar='K',
                    help='self-check: belt deviation = K [s] x robot acceleration, 0.1 s later (0 = no interaction)')
    a = ap.parse_args()
    if a.synthetic is not None:
        res = analyse(*synthetic(k=a.synthetic), hp_s=a.hp)
        label = f'synthetic K {a.synthetic}'
    else:
        if not a.bag or not a.belt_speed:
            ap.error('give a bag and --belt-speed (or --synthetic K)')
        tw, vw = read_wheel(a.bag, a.ns)
        tb, vb = read_belt_csv(a.belt_speed, a.smoothed)
        res = analyse(tw, vw, tb, vb, hp_s=a.hp)
        label = os.path.basename(os.path.normpath(a.bag))
    txt = report(res, label)
    print(txt)
    if a.out:
        with open(a.out, 'w') as f:
            f.write(txt + '\n')


if __name__ == '__main__':
    main()
