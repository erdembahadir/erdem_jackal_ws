#!/usr/bin/env python3
"""Robot position from the OAK-D video: track one AprilTag fixed on the robot (default ID 0, 100 mm) in a recording of
record_oakd.py, offline only.

OFFLINE GROUND TRUTH ONLY. Reads video.mjpeg / frames.csv / intrinsics.json of a <run>_oakd folder; no ROS, no network,
nothing published. Never an input to the estimator, controller or supervisor.

    python3 robot_tag.py ~/erdem_jackal_data/ground_truth/<run>_oakd [--tag-id 0] [--tag-size 0.100] [--workers 12]
    -> <dir>/robot_tag.csv (per frame: t_wall_s, t_mono_s, found, tag centre in the camera frame [m], corners) and the
       report on stdout (<dir>/robot_tag.txt)

Method:
- frames: the MJPEG stream split at the JPEG start-of-image markers (0xFFD8 cannot occur inside a JPEG's entropy-coded
  data because of byte stuffing), one row of frames.csv per frame; decoded and detected in parallel;
- detection: OpenCV aruco DICT_APRILTAG_36h11 with sub-pixel corner refinement (as belt_video); pose: solvePnP
  IPPE_SQUARE with the factory intrinsics and distortion;
- robot axis: the principal direction of the tag-centre motion over the run (the belt start and the x step dominate),
  signed so that the protocol's +50 mm x step is positive. Positions are relative to the median before the belt start;
- belt start t0: the first time the along-axis position falls 5 mm below the pre-start median and keeps falling (the dip);
  the x step is searched near t0 + 30 s (protocol) and its size measured as the plateau mean t0 + 40-50 s minus
  t0 + 20-29 s; jitter: std of the along-axis position (raw, and after subtracting a 1 s moving median) in steady windows.
"""
import argparse
import csv
import json
import mmap
import multiprocessing as mp
import os
import sys

import numpy as np

try:
    import cv2
except ImportError:                                       # depthai venv without OpenCV: borrow the system one
    sys.path.append('/usr/lib/python3/dist-packages')
    import cv2

_G = {}


def frame_offsets(path):
    with open(path, 'rb') as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as m:
        offs, i = [], m.find(b'\xff\xd8\xff')
        while i >= 0:
            offs.append(i)
            i = m.find(b'\xff\xd8\xff', i + 3)
        size = m.size()
    return np.array(offs + [size], np.int64)


def _init(path, K, D, tag_id, tag_size):
    _G['f'] = open(path, 'rb')
    _G['K'], _G['D'], _G['id'], _G['size'] = np.array(K), np.array(D), tag_id, tag_size
    _G['dict'] = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    p = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    _G['prm'] = p
    h = tag_size / 2
    _G['obj'] = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)


def _work(span):
    k, a, b = span
    f = _G['f']; f.seek(a)
    img = cv2.imdecode(np.frombuffer(f.read(b - a), np.uint8), cv2.IMREAD_GRAYSCALE)
    if img is None:
        return k, None
    corners, ids, _ = cv2.aruco.detectMarkers(img, _G['dict'], parameters=_G['prm'])
    if ids is None:
        return k, None
    for c, i in zip(corners, ids.ravel()):
        if int(i) == _G['id']:
            c = c.reshape(4, 2).astype(np.float32)
            ok, rv, tv = cv2.solvePnP(_G['obj'], c, _G['K'], _G['D'], flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                return k, (tv.ravel(), rv.ravel(), c.ravel())
    return k, None


def movmed(x, n):
    h = n // 2
    p = np.pad(x, h, mode='edge')
    return np.array([np.median(p[i:i + n]) for i in range(len(x))])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dir')
    ap.add_argument('--tag-id', type=int, default=0)
    ap.add_argument('--tag-size', type=float, default=0.100)
    ap.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    a = ap.parse_args(argv)
    d = os.path.expanduser(a.dir)
    rows = list(csv.DictReader(open(os.path.join(d, 'frames.csv'))))
    tw = np.array([float(r['t_wall_s']) for r in rows]); tm = np.array([float(r['t_host_mono_s']) for r in rows])
    cal = json.load(open(os.path.join(d, 'intrinsics.json')))
    offs = frame_offsets(os.path.join(d, 'video.mjpeg'))
    n = min(len(offs) - 1, len(rows))
    if len(offs) - 1 != len(rows):
        print(f'note: {len(offs) - 1} JPEG frames in the video, {len(rows)} rows in frames.csv; using {n}')
    spans = [(k, int(offs[k]), int(offs[k + 1])) for k in range(n)]
    res = [None] * n
    with mp.Pool(a.workers, initializer=_init, initargs=(os.path.join(d, 'video.mjpeg'), cal['K'], cal['dist'], a.tag_id, a.tag_size)) as pool:
        for k, r in pool.imap_unordered(_work, spans, chunksize=64):
            res[k] = r
    t = tm[:n] - tm[0]
    found = np.array([r is not None for r in res])
    P = np.full((n, 3), np.nan)
    for k, r in enumerate(res):
        if r is not None:
            P[k] = r[0]
    with open(os.path.join(d, 'robot_tag.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_wall_s', 't_mono_s', 'found', 'x_cam_m', 'y_cam_m', 'z_cam_m'] + [f'c{i}' for i in range(8)])
        for k in range(n):
            cs = res[k][2] if res[k] is not None else [''] * 8
            w.writerow([f'{tw[k]:.6f}', f'{tm[k]:.6f}', int(found[k])] + [f'{v:.5f}' if found[k] else '' for v in P[k]]
                       + [f'{v:.2f}' if found[k] else '' for v in cs])
    L = [f'robot tag ID {a.tag_id} ({1e3 * a.tag_size:.0f} mm), {os.path.basename(os.path.normpath(d))}: {n} frames, '
         f'{t[-1]:.1f} s, detected {100 * found.mean():.1f} %']
    if found.sum() < 100:
        L.append('too few detections for the analysis')
        print('\n'.join(L)); return 1
    # principal direction of the motion
    Q = P[found]; c0 = np.median(Q, axis=0)
    _, _, Vt = np.linalg.svd(Q - c0, full_matrices=False)
    u = Vt[0]
    s = np.full(n, np.nan); s[found] = (Q - c0) @ u
    v2 = Vt[1]; s2 = np.full(n, np.nan); s2[found] = (Q - c0) @ v2
    # belt start: the dip (robot pushed rearward); sign the axis by the x step (+50 mm at t0 + 30 s)
    sm = np.full(n, np.nan); kf = np.where(found)[0]
    sm[kf] = movmed(s[kf], 25)
    def t0_of(sig):
        base = np.nanmedian(sig[t < 10]) if np.any(t < 10) else np.nanmedian(sig[:500])
        for k in kf:
            if sig[k] < base - 0.005 and t[k] > 2:
                j = (t >= t[k]) & (t <= t[k] + 0.5)
                if np.nanmean(sig[j]) < sig[k]:
                    return t[k], base
        return None, base
    best = None
    for sg in (1, -1):
        t0, base = t0_of(sg * sm)
        if t0 is None:
            continue
        pre = (t >= t0 + 20) & (t <= t0 + 29); post = (t >= t0 + 40) & (t <= t0 + 50)
        step = np.nanmean(sg * sm[post]) - np.nanmean(sg * sm[pre]) if pre.any() and post.any() else np.nan
        if np.isfinite(step) and step > 0 and (best is None or step > best[2]):
            best = (sg, t0, step, base)
    if best is None:
        L.append('no belt-start dip followed by a positive step at t0 + 30 s found; axis sign / events unknown')
        print('\n'.join(L)); return 1
    sg, t0, step, base = best
    x = 1e3 * (sg * s - base)                             # mm along the robot axis, + = forward (x step direction)
    lat = 1e3 * (s2 - np.nanmedian(s2[t < t0]))
    def rate(lo, hi):
        k = (t >= lo) & (t < hi)
        return 100 * found[k].mean() if k.any() else np.nan
    phases = [('before the belt start', 0, t0 - 1), ('belt start t0-1 .. t0+10 s', t0 - 1, t0 + 10),
              ('steady t0+10 .. t0+29', t0 + 10, t0 + 29), ('x step t0+29 .. t0+55', t0 + 29, t0 + 55),
              ('y step t0+69 .. t0+95', t0 + 69, t0 + 95), ('STOP t0+109 .. end', t0 + 109, t[-1] + 1)]
    L.append(f'robot axis (camera frame, unit): [{sg * u[0]:+.3f} {sg * u[1]:+.3f} {sg * u[2]:+.3f}]; '
             f'2nd axis [{v2[0]:+.3f} {v2[1]:+.3f} {v2[2]:+.3f}]; tag at {np.linalg.norm(c0):.3f} m')
    L.append(f'belt start (dip onset) t0 = {t0:.2f} s from the recording start')
    L.append('detection rate per phase:')
    for nm, lo, hi in phases:
        L.append(f'  {nm:28s} {rate(lo, hi):5.1f} %')
    gaps = np.diff(np.r_[0, (~found).astype(int), 0]); st, en = np.where(gaps == 1)[0], np.where(gaps == -1)[0]
    lg = (en - st).max() if len(st) else 0
    L.append(f'  longest gap {lg} frames ({lg / 120:.2f} s at 120 fps)')
    kb = (t >= t0) & (t <= t0 + 10)
    i_pk = np.nanargmin(np.where(kb, x, np.nan))
    L.append(f'belt-start dip: peak {x[i_pk]:+.1f} mm at t0 + {t[i_pk] - t0:.2f} s')
    L.append(f'x step: plateau t0+40..50 minus t0+20..29 = {sg * step * 1e3:+.1f} mm (protocol +50 mm)')
    for nm, lo, hi in (('before the belt start (robot engaged, still)', max(0, t0 - 15), t0 - 1),
                       ('steady on the belt t0+15 .. t0+29', t0 + 15, t0 + 29)):
        k = (t >= lo) & (t < hi) & found
        if k.sum() > 100:
            xr = x[k]; hp = xr - movmed(xr, 121)
            L.append(f'jitter {nm}: along-axis std {np.std(xr):.2f} mm raw, {np.std(hp):.2f} mm after 1 s moving median '
                     f'(p-p {np.ptp(hp):.1f} mm); 2nd axis std {np.std(lat[k] - movmed(lat[k], 121)):.2f} mm; '
                     f'{k.sum()} frames')
    print('\n'.join(L))
    with open(os.path.join(d, 'robot_tag.txt'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    np.savez(os.path.join(d, 'robot_tag_series.npz'), t=t, x_mm=x, lat_mm=lat, found=found, t0=t0)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
