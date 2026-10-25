"""Excitation profiles of the system identification tool (pure functions, no ROS).

Every profile returns (t, v, w) sampled at `rate` Hz: commanded linear [m/s] and angular [rad/s] body velocity.
All profiles start and end at zero and return the robot close to where it started (steps forward and back, angular
steps left and right, yaw oscillation around the start heading); the sine sweep is the exception (it drives forward,
see `expected_motion`).
"""
import math

import numpy as np

HARD_MAX_V = 0.5        # [m/s]   absolute caps; the parameters may only lower them
HARD_MAX_W = 0.8        # [rad/s]

PROFILES = ('linear_steps', 'angular_steps', 'sine_sweep', 'yaw_osc')


def _seg(rate, dur, v=0.0, w=0.0):
    n = int(round(dur * rate))
    return np.full(n, v), np.full(n, w)


def _join(rate, segs):
    v = np.concatenate([s[0] for s in segs])
    w = np.concatenate([s[1] for s in segs])
    return np.arange(len(v)) / rate, v, w


def linear_steps(rate=50.0, speeds=(0.1, 0.2, 0.3, 0.5), hold=2.0):
    """0 -> +v -> 0 -> -v -> 0 for each speed, `hold` s each (net travel ~0)."""
    segs = [_seg(rate, 1.0)]
    for s in speeds:
        segs += [_seg(rate, hold, s), _seg(rate, hold), _seg(rate, hold, -s), _seg(rate, hold)]
    return _join(rate, segs)


def angular_steps(rate=50.0, rates=(0.3, -0.3, 0.6, -0.6), hold=1.5, rest=2.0):
    """Short yaw-rate steps, alternating sign so the heading returns to the start (max 0.9 rad = 52 deg)."""
    segs = [_seg(rate, 1.0)]
    for r in rates:
        segs += [_seg(rate, hold, 0.0, r), _seg(rate, rest)]
    return _join(rate, segs)


def sine_sweep(rate=50.0, mean=0.2, amp=0.05, f0=0.1, f1=3.0, duration=20.0, ramp=2.0):
    """Logarithmic chirp f0 -> f1 of amplitude `amp` around `mean` (linear channel), with a ramp to and from the mean."""
    t = np.arange(int(round(duration * rate))) / rate
    k = math.log(f1 / f0) / duration
    phase = 2 * math.pi * f0 * (np.exp(k * t) - 1.0) / k
    v_sweep = mean + amp * np.sin(phase)
    up = np.linspace(0.0, mean, int(round(ramp * rate)), endpoint=False)
    down = np.linspace(v_sweep[-1], 0.0, int(round(ramp * rate)))
    v = np.concatenate([np.zeros(int(rate)), up, v_sweep, down, np.zeros(int(rate))])
    return np.arange(len(v)) / rate, v, np.zeros_like(v)


def yaw_osc(rate=50.0, amp_deg=10.0, freq=0.5, duration=10.0, fade=2.0):
    """Heading oscillation of +-amp_deg around the start heading (no full turns); w = d/dt of the faded sine."""
    t = np.arange(int(round(duration * rate))) / rate
    env = np.clip(np.minimum(t, duration - t) / fade, 0.0, 1.0)
    yaw = math.radians(amp_deg) * env * np.sin(2 * math.pi * freq * t)
    w = np.gradient(yaw, 1.0 / rate)
    w = np.concatenate([np.zeros(int(rate)), w, np.zeros(int(rate))])
    return np.arange(len(w)) / rate, np.zeros_like(w), w


def make(name, rate=50.0, **kw):
    fn = {'linear_steps': linear_steps, 'angular_steps': angular_steps, 'sine_sweep': sine_sweep, 'yaw_osc': yaw_osc}
    if name not in fn:
        raise ValueError(f'unknown profile {name!r}; one of {", ".join(PROFILES)}')
    return fn[name](rate=rate, **kw)


def check_limits(v, w, max_v, max_w):
    """'' if the profile respects the limits (which may not exceed the hard caps), else the reason."""
    if max_v > HARD_MAX_V or max_w > HARD_MAX_W:
        return f'limits above the hard caps (|v| <= {HARD_MAX_V} m/s, |w| <= {HARD_MAX_W} rad/s)'
    if np.max(np.abs(v)) > max_v + 1e-9:
        return f'profile needs |v| = {np.max(np.abs(v)):.2f} m/s > limit {max_v} m/s'
    if np.max(np.abs(w)) > max_w + 1e-9:
        return f'profile needs |w| = {np.max(np.abs(w)):.2f} rad/s > limit {max_w} rad/s'
    return ''


def expected_motion(t, v, w):
    """Dead-reckoned path of the ideal robot: dict with duration, net displacement, max distance, heading range."""
    dt = t[1] - t[0] if len(t) > 1 else 0.0
    yaw = np.cumsum(w) * dt
    x = np.cumsum(v * np.cos(yaw)) * dt
    y = np.cumsum(v * np.sin(yaw)) * dt
    r = np.hypot(x, y)
    return {'duration_s': float(len(t) * dt), 'net_m': float(r[-1]) if len(r) else 0.0,
            'max_distance_m': float(r.max()) if len(r) else 0.0, 'path_length_m': float(np.sum(np.abs(v)) * dt),
            'yaw_min_deg': float(np.degrees(yaw.min())) if len(yaw) else 0.0,
            'yaw_max_deg': float(np.degrees(yaw.max())) if len(yaw) else 0.0}


def describe(name, t, v, w):
    m = expected_motion(t, v, w)
    return (f'profile {name}: {m["duration_s"]:.1f} s, |v| max {np.max(np.abs(v)):.2f} m/s, |w| max {np.max(np.abs(w)):.2f} rad/s\n'
            f'  expected travel (ideal robot, no slip): path {m["path_length_m"]:.2f} m, max distance from the start '
            f'{m["max_distance_m"]:.2f} m, ends {m["net_m"]:.2f} m from the start; heading {m["yaw_min_deg"]:+.0f} .. '
            f'{m["yaw_max_deg"]:+.0f} deg')
