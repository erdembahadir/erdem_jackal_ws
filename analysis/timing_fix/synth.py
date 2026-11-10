"""Synthetic floor step run for the timing test: known delays, a 2D room, a rotating 10 Hz lidar with per-packet times.

make_run(lidar_stamp_error=d) returns the same dict as timing_core.read_bag(lidar='cloud'): the lidar points are measured at
their true time t but stamped t - d (d > 0: lidar stamps early, as the belt data of 28 Oct suggested).  Truth: the chassis
speed follows the command through dead time `act_dead` and a first-order lag `act_tau`; the wheel speed is stamped exactly; the
IMU is stamped `imu_late` late.
"""
import numpy as np

from timing_core import select_scan_points

WALLS = [((-4.0, -3.0), (6.0, -3.0)), ((6.0, -3.0), (6.0, 3.5)), ((6.0, 3.5), (-4.0, 3.5)), ((-4.0, 3.5), (-4.0, -3.0))]
PILLARS = [(2.0, 1.5, 0.15), (-1.5, -1.8, 0.2), (4.0, -1.0, 0.12), (0.5, 2.6, 0.25), (-3.0, 1.0, 0.15), (3.0, -2.4, 0.2)]


def cast(ox, oy, ang):
    """2D ray cast from (ox, oy) at angles ang: range to the nearest wall / pillar."""
    dx, dy = np.cos(ang), np.sin(ang)
    best = np.full(ang.shape, np.inf)
    for (x1, y1), (x2, y2) in WALLS:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
            u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
        ok = (t > 0) & (u >= 0) & (u <= 1)
        best = np.where(ok & (t < best), t, best)
    for cx, cy, r in PILLARS:
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        with np.errstate(invalid='ignore'):
            t = -b - np.sqrt(disc)
        ok = (disc > 0) & (t > 0)
        best = np.where(ok & (t < best), t, best)
    return best


def step_profile(rate=50.0, speeds=(0.05, 0.08, 0.10, 0.20), hold=2.0):
    segs = [np.zeros(int(rate))]
    for s in speeds:
        for v in (s, 0.0, -s, 0.0):
            segs.append(np.full(int(hold * rate), v))
    v = np.concatenate(segs)
    return np.arange(len(v)) / rate, v


def make_run(lidar_stamp_error=0.0, act_dead=0.08, act_tau=0.075, imu_late=0.015, heading=0.4, seed=1, t_start=1000.0,
             az_steps=1000, noise=0.01):
    rng = np.random.default_rng(seed)
    tc, vc = step_profile()
    tc = tc + t_start
    dt = 0.001
    tt = np.arange(tc[0], tc[-1] + 3.0, dt)
    u = np.interp(tt - act_dead, tc, vc, left=0.0, right=0.0)
    u = np.where(tt - act_dead > tc[-1], 0.0, u)
    v = np.zeros_like(tt)
    for k in range(1, len(tt)):
        v[k] = v[k - 1] + (u[k] - v[k - 1]) * dt / act_tau
    s = np.concatenate([[0.0], np.cumsum(v[1:] * dt)])
    px, py = s * np.cos(heading), s * np.sin(heading)
    acc = np.gradient(v, tt)
    # messages
    cmd = np.c_[tc, vc, tc]
    tw = np.arange(tt[0], tt[-1], 0.02)
    wheel = np.c_[tw, np.interp(tw, tt, v) + rng.normal(0, 0.002, len(tw)), tw]
    ti = np.arange(tt[0], tt[-1], 0.02)
    a_i = np.interp(ti, tt, acc) + rng.normal(0, 0.02, len(ti))
    imu = np.c_[ti + imu_late, a_i, rng.normal(0, 0.02, len(ti)), ti + imu_late]
    scans = []
    period = 0.1
    t0 = tt[0] + 0.05
    while t0 + period < tt[-1] - 0.1:
        k = np.arange(az_steps)
        tp = t0 + k * period / az_steps                  # true time of each azimuth column
        tp_pkt = t0 + (k // 8) * 8 * period / az_steps   # per-packet time (8 columns per packet)
        az = 2 * np.pi * k / az_steps
        ox, oy = np.interp(tp, tt, px), np.interp(tp, tt, py)
        r = cast(ox, oy, az)
        r = r + rng.normal(0, noise, r.shape)
        x, y = r * np.cos(az), r * np.sin(az)            # lidar frame = world-aligned (no yaw in this test)
        z = np.zeros_like(x)
        ok = np.isfinite(r)
        pts, ptt = select_scan_points(x[ok].astype(np.float32), y[ok].astype(np.float32), z[ok].astype(np.float32),
                                      np.zeros(ok.sum(), np.uint16), tp_pkt[ok] - lidar_stamp_error)
        scans.append((t0 - lidar_stamp_error, pts, ptt))
        t0 += period
    return {'cmd': cmd, 'wheel': wheel, 'imu': imu, 'pose': np.zeros((0, 4)), 'scans': scans, 'topics': [],
            'truth': {'act_dead': act_dead, 'act_tau': act_tau, 'imu_late': imu_late, 'lidar_stamp_error': lidar_stamp_error}}
