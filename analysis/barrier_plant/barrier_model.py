"""Python port of the lateral barrier (src/treadmill/erdem_treadmill_control/include/.../barrier.hpp, lateral part) plus a
closed-loop simulation against an arbitrary 'true' yaw plant.  Same logic line by line; defaults = the robot config
(control_robot.yaml does not override gain_min / gain_max / hold / horizon: they are struct defaults)."""
import math
from dataclasses import dataclass, field, replace
import numpy as np


@dataclass
class P:                        # LateralBarrierParams (robot values)
    t_dead: float = 0.12
    tau_w: float = 0.15
    a_w: float = 4.0
    d_min: float = 0.008
    hold: float = 0.10
    gain_max: float = 1.25
    gain_min: float = 0.85
    horizon: float = 3.0
    dt: float = 0.02
    n_cand: int = 41


@dataclass
class G:                        # BeltGeometry
    side_edge_y: float = 0.25
    robot_length: float = 0.508
    robot_width: float = 0.43


def lag_step(rate, target, p):
    d = (target - rate) * p.dt / (p.tau_w + p.dt)
    return rate + min(max(d, -p.a_w * p.dt), p.a_w * p.dt)


class State:
    def __init__(self):
        self.pipe, self.rate = [], 0.0

    def push(self, w, p):                      # one entry per supervisor cycle (dt)
        n_len = max(1, round(p.t_dead / p.dt))
        self.pipe.append(w)
        while len(self.pipe) > n_len:
            self.rate = lag_step(self.rate, self.pipe.pop(0), p)


def side_margin(y, ps, g):
    return g.side_edge_y - (abs(y) + 0.5 * g.robot_length * abs(math.sin(ps)) + 0.5 * g.robot_width * abs(math.cos(ps)))


def min_margin(wc, st, y, yaw, v, w_rec, g, p):
    n_d = max(1, round(p.t_dead / p.dt))
    seq = [st.rate] * max(0, n_d - len(st.pipe)) + list(st.pipe)
    seq += [wc] * max(1, round(p.hold / p.dt))
    yy, ps, r = y, yaw, st.rate
    mn = side_margin(yy, ps, g)
    for k in range(math.ceil(p.horizon / p.dt)):
        if k < len(seq):
            target = seq[k]
        else:
            brake = math.sqrt(2.0 * p.a_w * p.gain_min * abs(ps))
            target = -math.copysign(min(w_rec, brake / p.gain_min), ps)
            if abs(ps) < 1e-4 and abs(r) < 1e-3:
                break
        r = lag_step(r, target, p)
        outward = r * ps > 0.0 or (ps == 0.0 and r * yy >= 0.0)
        gain = p.gain_max if outward else p.gain_min
        yy += v * math.sin(ps) * p.dt
        ps += gain * r * p.dt
        mn = min(mn, side_margin(yy, ps, g))
    return mn


def barrier(w_cmd, st, y, yaw, v, w_max, g, p):
    m0 = min_margin(w_cmd, st, y, yaw, v, w_max, g, p)
    if m0 >= p.d_min:
        return w_cmd, False, m0
    best_w, best_d, safe_w, safe_m = w_cmd, 1e9, w_cmd, m0
    for i in range(p.n_cand):
        wc = -w_max + 2.0 * w_max * i / (p.n_cand - 1)
        m = min_margin(wc, st, y, yaw, v, w_max, g, p)
        if m >= p.d_min and abs(wc - w_cmd) < best_d:
            best_d, best_w = abs(wc - w_cmd), wc
        if m > safe_m:
            safe_m, safe_w = m, wc
    if best_d < 1e9:
        return best_w, True, min_margin(best_w, st, y, yaw, v, w_max, g, p)
    return safe_w, True, safe_m


@dataclass
class Plant:                    # true yaw response: w_out -> dead time T -> first-order lag tau (slew a_w) -> gain k
    k: float = 1.0
    tau: float = 0.15
    T: float = 0.12
    a_w: float = 4.0
    g_kin: float = 1.0          # dy/dt = g_kin v sin(yaw)


def simulate(plant, bp, g, wfun, v=0.278, y0=0.0, yaw0=0.0, t_end=30.0, w_max=0.5, sub=4, use_barrier=True):
    """Closed loop: wfun(t, y, yaw) is the (adversarial) controller command, the barrier acts on it every bp.dt.
    Returns min actual side margin [m], time of it, fraction of cycles the barrier was active, trajectory."""
    dt = bp.dt
    h = dt / sub
    nT = max(0, round(plant.T / h))
    buf = [0.0] * nT
    r = 0.0
    y, ps, st = y0, yaw0, State()
    mn, tmn, act, ncyc = side_margin(y, ps, g), 0.0, 0, 0
    tr = []
    for i in range(int(t_end / dt)):
        t = i * dt
        w = float(np.clip(wfun(t, y, ps), -w_max, w_max))
        a = False
        if use_barrier:
            w, a, _ = barrier(w, st, y, ps, v, w_max, g, bp)
        w = float(np.clip(w, -w_max, w_max))
        st.push(w, bp)
        act += a; ncyc += 1
        for _ in range(sub):
            buf.append(w)
            wd = buf.pop(0) if nT else w
            d = (wd - r) * (1 - math.exp(-h / max(plant.tau, 1e-6)))
            r += min(max(d, -plant.a_w * h), plant.a_w * h)
            y += plant.g_kin * v * math.sin(ps) * h
            ps += plant.k * r * h
            m = side_margin(y, ps, g)
            if m < mn:
                mn, tmn = m, t
        tr.append((t, y, ps, r, w, a))
    return mn, tmn, act / ncyc, np.array(tr)
