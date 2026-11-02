"""Deadband ramp of deadband_ramp (pure functions, no ROS): a slow linear velocity ramp up, hold, ramp down, rest, then the same in reverse."""
import numpy as np

HARD_CAP = 0.02         # [m/s] absolute; a profile above it is refused, a command above it is clipped


def capped(v):
    """The last check before a command is sent."""
    return float(np.clip(v, -HARD_CAP, HARD_CAP))


def make(peak=0.015, ramp_time=60.0, hold=5.0, rest=5.0, rate=50.0):
    """(t, v): 0 -> +peak over ramp_time, hold, -> 0 over ramp_time, rest, then the same with -peak.  Raises ValueError above HARD_CAP."""
    if not 0.0 < peak <= HARD_CAP:
        raise ValueError(f'peak {peak} m/s is outside (0, {HARD_CAP}]')
    n, nh, nr = int(round(ramp_time * rate)), int(round(hold * rate)), int(round(rest * rate))
    half = np.concatenate((np.linspace(0.0, peak, n), np.full(nh, peak), np.linspace(peak, 0.0, n), np.zeros(nr)))
    v = np.concatenate((half, -half))
    return np.arange(len(v)) / rate, v


def max_travel(t, v):
    """Largest distance from the start the command would drive [m]."""
    return float(np.abs(np.cumsum(v) * (t[1] - t[0])).max())


def other_publishers(node_names):
    """Publishers that would fight the ramp on cmd_vel.  cmd_vel_bridge exists only in the simulator (the robot has no publisher there without the control stack)."""
    return sorted(n for n in node_names if n != 'cmd_vel_bridge')


class TravelGuard:
    """Distance from the start, integrated from the measured speed; True once it exceeds the limit."""

    def __init__(self, limit):
        self.limit, self.x, self.t = limit, 0.0, None

    def update(self, t, v):
        if self.t is not None:
            self.x += v * max(t - self.t, 0.0)
        self.t = t
        return abs(self.x) > self.limit
