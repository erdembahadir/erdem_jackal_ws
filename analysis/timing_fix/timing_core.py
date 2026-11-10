"""Core of the timing test (analysis/timing_fix): sensor time lines against the velocity command, on the floor.

Signals (all as forward velocity [m/s] on their own message time line):
  cmd     /<ns>/platform/cmd_vel (TwistStamped, the twist_mux output; stamp = PC time when it was sent)
  wheel   /<ns>/platform/joint_states, mean of the 4 wheel speeds x 0.098 m (stamped on the robot PC at publish)
  imu     /<ns>/sensors/imu_0/data, the forward acceleration integrated (the axis and sign are picked by correlation)
  lidar   from the raw XT32 cloud by 2D scan matching against a keyframe (lidar_odometry_2d); two time tags per scan:
            'stamp'  the header stamp (what the localizer and the EKF use: first packet of the frame)
            'point'  the mean per-point time of the points used in the match (the instant the pose really describes)
          or from /treadmill/lidar_pose (belt runs; header stamp only).
Every signal goes through the same zero-phase band-pass (no phase shift), then lag(ref -> sig) by cross-correlation:
lag L > 0 means sig(t) ~ ref(t - L) (sig is later).  numpy / scipy only.
"""
import os

import numpy as np
from scipy.signal import butter, csd, sosfiltfilt, welch
from scipy.spatial import cKDTree

WHEEL_R = 0.098


# ----------------------------------------------------------------------------------------------------------------- bag reading
def _stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def cloud_arrays(m):
    """x, y, z, ring, per-point time of a PointCloud2 (XT32 layout: x y z float32, ring uint16, timestamp float64)."""
    f = {x.name: x for x in m.fields}
    a = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)

    def col(name, dt):
        o = f[name].offset
        return a[:, o:o + np.dtype(dt).itemsize].copy().view(dt).ravel()
    ring = col('ring', '<u2') if 'ring' in f else np.zeros(len(a), np.uint16)
    pt = col('timestamp', '<f8') if 'timestamp' in f else np.full(len(a), np.nan)
    return col('x', '<f4'), col('y', '<f4'), col('z', '<f4'), ring, pt


def select_scan_points(x, y, z, ring, pt, z_band=(-0.15, 0.25), r_band=(0.8, 20.0), voxel=0.05):
    """2D points for scan matching: a horizontal slab around the lidar (z in the lidar frame), outside the robot, voxel-thinned.
    Returns (N x 2 points, N per-point times)."""
    r = np.hypot(x, y)
    k = np.isfinite(x) & (z > z_band[0]) & (z < z_band[1]) & (r > r_band[0]) & (r < r_band[1])
    p, t = np.c_[x[k], y[k]].astype(float), pt[k].astype(float)
    if len(p) == 0:
        return p, t
    key = np.floor(p / voxel).astype(np.int64)
    _, idx = np.unique(key[:, 0] * 1000003 + key[:, 1], return_index=True)
    return p[idx], t[idx]


def read_bag(path, ns='j100_0948', lidar='cloud', max_scans=None):
    """Read the timing signals of one bag.  lidar: 'cloud' (raw XT32), 'pose' (/treadmill/lidar_pose) or 'none'.
    Returns a dict of numpy arrays plus 'cloud_check' (stamp / point time / receive statistics of the clouds)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    T = {'cmd': f'/{ns}/platform/cmd_vel', 'wheel': f'/{ns}/platform/joint_states', 'imu': f'/{ns}/sensors/imu_0/data',
         'cloud': f'/{ns}/sensors/lidar3d_0/points', 'pose': '/treadmill/lidar_pose'}
    want = [T['cmd'], T['wheel'], T['imu']] + ([T[lidar]] if lidar in ('cloud', 'pose') else [])
    want = [w for w in want if w in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {w: get_message(types[w]) for w in want}
    cmd, wheel, imu, pose, scans, cc = [], [], [], [], [], []
    while r.has_next():
        topic, data, trecv = r.read_next()
        trecv *= 1e-9
        if topic == T['cloud']:
            if max_scans is not None and len(scans) >= max_scans:
                continue
            m = deserialize_message(data, cls[topic])
            x, y, z, ring, pt = cloud_arrays(m)
            h = _stamp(m.header)
            p, tp = select_scan_points(x, y, z, ring, pt)
            scans.append((h, p, tp))
            cc.append((h, trecv, np.nanmin(pt) - h, np.nanmax(pt) - h))
            continue
        m = deserialize_message(data, cls[topic])
        if topic == T['cmd']:
            cmd.append((_stamp(m.header), m.twist.linear.x, trecv))
        elif topic == T['wheel']:
            if len(m.velocity) >= 4:
                wheel.append((_stamp(m.header), float(np.mean(m.velocity[:4])) * WHEEL_R, trecv))
        elif topic == T['imu']:
            a = m.linear_acceleration
            imu.append((_stamp(m.header), a.x, a.y, trecv))
        elif topic == T['pose']:
            if m.valid:
                pose.append((_stamp(m.header), m.x, m.y, trecv))
    out = {'cmd': np.array(cmd).reshape(-1, 3), 'wheel': np.array(wheel).reshape(-1, 3), 'imu': np.array(imu).reshape(-1, 4),
           'pose': np.array(pose).reshape(-1, 4), 'scans': scans, 'topics': want}
    if cc:
        c = np.array(cc)
        fi = np.diff(c[:, 0])
        out['cloud_check'] = {'n': len(c), 'age_median': float(np.median(c[:, 1] - c[:, 0])),
                              'age_p95': float(np.percentile(c[:, 1] - c[:, 0], 95)),
                              'first_point_minus_stamp': float(np.nanmedian(c[:, 2])),
                              'last_point_minus_stamp': float(np.nanmedian(c[:, 3])),
                              'frame_interval_mean': float(fi.mean()) if len(fi) else float('nan'),
                              'frame_interval_std': float(fi.std()) if len(fi) else float('nan')}
    return out


# ---------------------------------------------------------------------------------------------------------------- scan matching
def _rigid_2d(a, b):
    """R, t minimising |R a + t - b| (Kabsch, 2D)."""
    ca, cb = a.mean(0), b.mean(0)
    H = (a - ca).T @ (b - cb)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


def icp_2d(src, tree, dst, T0, iters=30, max_d=0.3):
    """Point-to-point ICP of src onto dst (tree = cKDTree(dst)), start T0 (3x3).  Returns (T, inlier mask, rms)."""
    T = T0.copy()
    inl = np.zeros(len(src), bool)
    rms = np.inf
    for it in range(iters):
        p = src @ T[:2, :2].T + T[:2, 2]
        d, j = tree.query(p)
        thr = min(max_d, max(0.05, 3.0 * np.median(d)))
        inl = d < thr
        if inl.sum() < 30:
            break
        R, t = _rigid_2d(p[inl], dst[j[inl]])
        D = np.eye(3)
        D[:2, :2], D[:2, 2] = R, t
        T = D @ T
        rms = float(np.sqrt(np.mean(d[inl] ** 2)))
        if np.linalg.norm(t) < 1e-5 and abs(np.arctan2(R[1, 0], R[0, 0])) < 1e-6:
            break
    return T, inl, rms


def lidar_odometry_2d(scans, rekey_dist=0.6, rekey_yaw=0.25):
    """Poses of the lidar from scan matching against a keyframe.  scans: list of (header stamp, N x 2 points, N point times).
    Returns an array of rows (stamp, point time, x, y, yaw, inlier fraction, rms) in the frame of the first scan.  The point
    time is the mean per-point time of the matched points of the current scan (the scan's own smear is averaged the same way).
    """
    rows = []
    key, key_tree, Tkey = None, None, np.eye(3)       # Tkey: pose of the keyframe in the world (first scan) frame
    Trel, Tprev_rel, prev_t = np.eye(3), np.eye(3), None
    for h, p, tp in scans:
        if len(p) < 50:
            continue
        if key is None:
            key, key_tree = p, cKDTree(p)
            rows.append((h, float(np.nanmean(tp)), 0.0, 0.0, 0.0, 1.0, 0.0))
            prev_t = h
            continue
        # constant-velocity guess relative to the keyframe
        guess = Trel @ np.linalg.inv(Tprev_rel) @ Trel if prev_t is not None else Trel
        T, inl, rms = icp_2d(p, key_tree, key, guess)
        if inl.sum() < 30:
            T, inl, rms = icp_2d(p, key_tree, key, Trel)
        Tprev_rel, Trel, prev_t = Trel, T, h
        Tw = Tkey @ T
        tpt = float(np.nanmean(tp[inl])) if inl.any() and np.isfinite(tp).any() else np.nan
        rows.append((h, tpt, Tw[0, 2], Tw[1, 2], float(np.arctan2(Tw[1, 0], Tw[0, 0])), float(inl.mean()), rms))
        if np.hypot(T[0, 2], T[1, 2]) > rekey_dist or abs(np.arctan2(T[1, 0], T[0, 0])) > rekey_yaw:
            Tkey = Tw
            key, key_tree = p, cKDTree(p)
            Trel, Tprev_rel = np.eye(3), np.linalg.inv(T) @ Tprev_rel
    return np.array(rows).reshape(-1, 7)


def path_speed(t, x, y):
    """Signed speed along the main direction of travel (PCA of the positions); the sign is fixed later by correlation."""
    P = np.c_[x, y] - np.c_[x, y].mean(0)
    _, _, Vt = np.linalg.svd(P, full_matrices=False)
    s = P @ Vt[0]
    return np.gradient(s, t)


# -------------------------------------------------------------------------------------------------------------- signal handling
def grid(t0, t1, dt=0.005):
    return np.arange(t0, t1, dt)


def bandpass(u, dt, lo=0.05, hi=4.0):
    """Zero-phase band-pass (Butterworth, forward-backward: no phase shift, so no lag bias)."""
    sos = butter(2, [lo, hi], btype='band', fs=1.0 / dt, output='sos')
    return sosfiltfilt(sos, u)


def imu_speed(t, ax, ay, ref_t, ref_v):
    """Forward velocity from the IMU: pick the axis (x or y) and sign that best match d/dt of the reference speed, integrate.
    The drift is removed later by the band-pass.  Returns (t, v, axis label)."""
    best = None
    for lab, a in (('x', ax), ('y', ay)):
        dv = np.gradient(np.interp(t, ref_t, ref_v), t)
        a0 = a - np.median(a)
        c = np.corrcoef(a0, dv)[0, 1] if a0.std() > 0 and dv.std() > 0 else 0.0
        if best is None or abs(c) > abs(best[0]):
            best = (c, lab, a0)
    c, lab, a0 = best
    a0 = a0 * np.sign(c or 1.0)
    v = np.concatenate([[0.0], np.cumsum(0.5 * (a0[1:] + a0[:-1]) * np.diff(t))])
    return t, v, f'{"+" if c >= 0 else "-"}{lab} (corr with d/dt wheel {abs(c):.2f})'


def lag(t_ref, s_ref, t_sig, s_sig, t0, t1, lo=-0.3, hi=0.4, dt=0.005, band=(0.05, 4.0)):
    """lag(ref -> sig) [s] and the peak correlation on [t0, t1]; L > 0: sig later.  Parabolic refinement of the peak."""
    tt = grid(t0, t1, dt)
    if len(tt) < 200:
        return np.nan, np.nan
    A = bandpass(np.interp(tt, t_ref, s_ref), dt, *band)
    Bf = bandpass(np.interp(tt, t_sig, s_sig), dt, *band)
    m = int(round(max(abs(lo), abs(hi)) / dt)) + 2
    core = slice(m, len(tt) - m)
    a = A[core] - A[core].mean()
    Ls = np.arange(lo, hi + dt / 2, dt)
    cs = []
    for L in Ls:
        b = np.interp(tt[core] + L, tt, Bf)
        b = b - b.mean()
        den = np.sqrt(np.dot(a, a) * np.dot(b, b))
        cs.append(np.dot(a, b) / den if den > 0 else 0.0)
    cs = np.array(cs)
    i = int(np.argmax(cs))
    if 0 < i < len(cs) - 1:
        y0, y1, y2 = cs[i - 1], cs[i], cs[i + 1]
        den = y0 - 2 * y1 + y2
        off = 0.5 * (y0 - y2) / den if den != 0 else 0.0
        return float(Ls[i] + off * dt), float(y1)
    return float(Ls[i]), float(cs[i])


def phase_delay(t_ref, s_ref, t_sig, s_sig, t0, t1, freqs=(0.3, 0.5, 0.8, 1.2, 1.7, 2.5), dt=0.01, seg=10.0):
    """Delay implied by the cross-spectrum phase at several frequencies: [(f, coherence, delay s)].  A pure time offset gives
    the same delay at every frequency; a dynamic (e.g. a compliant belt) does not."""
    tt = grid(t0, t1, dt)
    A = np.interp(tt, t_ref, s_ref)
    B = np.interp(tt, t_sig, s_sig)
    A, B = A - A.mean(), B - B.mean()
    n = min(len(tt), int(seg / dt))
    f, P = csd(A, B, fs=1 / dt, nperseg=n)
    _, Pa = welch(A, fs=1 / dt, nperseg=n)
    _, Pb = welch(B, fs=1 / dt, nperseg=n)
    coh = np.abs(P) ** 2 / np.maximum(Pa * Pb, 1e-30)
    out = []
    for fi in freqs:
        i = int(np.argmin(abs(f - fi)))
        out.append((float(f[i]), float(coh[i]), float(-np.angle(P[i]) / (2 * np.pi * f[i]))))
    return out


def motion_windows(t, v, thr=0.02, pad=1.0, min_len=3.0, max_len=10.0):
    """Windows around the moving parts of a run (|v| > thr), merged and split to <= max_len s, each padded by `pad` s."""
    mov = np.abs(v) > thr
    if not mov.any():
        return []
    idx = np.flatnonzero(np.diff(np.r_[0, mov.astype(int), 0]))
    segs = [(t[a], t[min(b, len(t)) - 1]) for a, b in zip(idx[::2], idx[1::2])]
    merged = []
    for s, e in segs:
        if merged and s - merged[-1][1] < 2 * pad:
            merged[-1] = (merged[-1][0], e)
        else:
            merged.append((s, e))
    out = []
    for s, e in merged:
        s, e = s - pad, e + pad
        n = max(1, int(np.ceil((e - s) / max_len)))
        for k in range(n):
            a, b = s + k * (e - s) / n, s + (k + 1) * (e - s) / n
            if b - a >= min_len:
                out.append((a, b))
    return out
