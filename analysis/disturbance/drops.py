#!/usr/bin/env python3
"""Per-drop metrics of the box block (numpy only; used by quicklook.py on the robot and box_drops.py on the PC).

A "drop" = a box laid on the running belt that the robot's wheels then drive over. Event time = the wheel impact seen in the IMU
(high-passed linear-acceleration z), or a given time. Per drop, from a pose series (x, y [mm], yaw [deg]; lidar pose or OAK-D tag):
  peaks x / y / yaw  = largest |deviation| from the median of the 5-1 s before the event (signed), in the window from the event to the next
                       event - 0.5 s (at most `win` s);
  recovery           = time from the event until max(|dx|, |dy|) stays below `tol` (5 mm) to the end of the window, on a 0.5 s moving
                       median; None if not recovered inside the window;
  barrier            = supervisor `barrier,...` events in [event - 1 s, window end].
"""
import numpy as np


def _movmed(x, n):
    if n < 2:
        return np.asarray(x, float)
    h = n // 2
    p = np.pad(np.asarray(x, float), h, mode='edge')
    return np.array([np.nanmedian(p[i:i + n]) for i in range(len(x))])


def imu_events(t, az, hi=8.0, min_sep=4.0, gap=2.0, hp_s=1.0):
    """Impact events from the IMU z acceleration: samples of the high-passed signal (1 s moving mean removed) above `hi` robust sigmas
    (1.4826 MAD); samples less than `gap` s apart form one event (the robot keeps ringing for seconds after a wheel hits a box), events
    closer than `min_sep` s merge. The event time is the FIRST strong sample (the sharp front; a precursor before it, e.g. the box touching
    the wheel, is up to ~2 s earlier on 11 Nov). Returns [(t_first, t_peak, peak_in_sigma)]."""
    t = np.asarray(t, float); az = np.asarray(az, float)
    dt = np.median(np.diff(t))
    n = max(3, int(round(hp_s / dt)))
    k = np.ones(n) / n
    s = az - np.convolve(np.pad(az, (n // 2, n - 1 - n // 2), mode='edge'), k, 'valid')
    sig = 1.4826 * np.median(np.abs(s - np.median(s)))
    if sig <= 0:
        return []
    a = np.abs(s) / sig
    cl = []
    for i in np.where(a > hi)[0]:
        if cl and t[i] - t[cl[-1][-1]] < gap:
            cl[-1].append(i)
        else:
            cl.append([i])
    out = []
    for c in cl:
        j = int(c[int(np.argmax(a[c]))])
        if out and t[c[0]] - out[-1][1] < min_sep:
            continue
        out.append((float(t[c[0]]), float(t[j]), float(a[j])))
    return out


def impacts_from_marks(mark_times, impacts, max_delay=15.0):
    """Match each mark time (laid on the belt, robot clock) to the first IMU impact within [mark - 1, mark + max_delay]; the mark time if none."""
    res = []
    for m in mark_times:
        c = [t for t in impacts if m - 1.0 <= t <= m + max_delay]
        res.append((c[0], True) if c else (m, False))
    return res


def drop_metrics(t, x, y, yaw, events, barrier_times=(), barrier_names=(), pre=(5.0, 1.0), win=15.0, tol=5.0, smooth_s=0.5):
    t = np.asarray(t, float)
    dt = np.median(np.diff(t))
    n = max(1, int(round(smooth_s / dt)))
    xs, ys, ws = (_movmed(v, n) for v in (x, y, yaw))
    rows = []
    for i, te in enumerate(events):
        end = te + win
        if i + 1 < len(events):
            end = min(end, events[i + 1] - 0.5)
        b = (t >= te - pre[0]) & (t <= te - pre[1])
        if b.sum() < 3 or ((t >= te) & (t <= end)).sum() < 3:
            rows.append(None); continue
        base = [np.nanmedian(v[b]) for v in (xs, ys, ws)]
        w = (t >= te) & (t <= end)
        dev = [v[w] - bb for v, bb in zip((xs, ys, ws), base)]
        tw = t[w]
        pk = [float(d[np.nanargmax(np.abs(d))]) for d in dev]
        tpk = [float(tw[np.nanargmax(np.abs(d))] - te) for d in dev]
        exc = (np.abs(dev[0]) >= tol) | (np.abs(dev[1]) >= tol)
        if not exc.any():
            rec = 0.0
        elif exc[-1]:
            rec = None
        else:
            rec = float(tw[np.where(exc)[0][-1] + 1] - te)
        bar = [nm for tb, nm in zip(barrier_times, barrier_names) if te - 1.0 <= tb <= end]
        rows.append({'t': float(te), 'win_end': float(end), 'peak': pk, 'peak_t': tpk, 'recovery_s': rec, 'barrier': bar})
    return rows


def format_rows(rows, label='', tol=5.0):
    L = [f'  drop  t [s]    x peak [mm]  y peak [mm]  yaw peak [deg]  recovery to {tol:.0f} mm [s]  barrier']
    for i, r in enumerate(rows):
        if r is None:
            L.append(f'  {i + 1:3d}   (no data before / after)'); continue
        rec = 'not within the window' if r['recovery_s'] is None else f'{r["recovery_s"]:.1f}'
        L.append(f'  {i + 1:3d}   {r["t"]:6.1f}   {r["peak"][0]:+10.1f}  {r["peak"][1]:+11.1f}  {r["peak"][2]:+13.2f}  {rec:>26s}  '
                 + ('YES ' + ','.join(r['barrier']) if r['barrier'] else 'no'))
    return L
