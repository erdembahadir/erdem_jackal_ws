#!/usr/bin/env python3
"""Safety envelope of the supervisor's fault walk (docs/FAULT_BEHAVIOUR.md): 1-D ground-frame model x' = v_robot - v_belt.

Fault at t = 0.  The console alarm comes at t = alarm (0.5 s for an estimate / controller fault = hold_time, 0 for a limit).
Robot command: belt speed v0 until fault_walk_time, then a ramp to zero at fault_ramp_decel; the wheels follow through the measured
actuator (26 Oct sysid, conservative: delay 0.10 s, first-order tau 0.086 s).  The safety key is pulled key s after the alarm and the
belt then decelerates at a_key to zero.  Output: worst forward / rearward excursion over belt speeds 0.278-0.5 m/s against the
clearances at x0 = +0.03 m (robot 0.508 m long, belt 1.40 m, hood assumed at the belt front edge): hood 0.416 m, rear 0.476 m.

  python3 analysis/robot_bringup/walk_model.py [--walk 2.0] [--ramp 0.5]
"""
import argparse

FRONT, REAR = 0.416, 0.476
SPEEDS = (0.278, 0.3, 0.4, 0.5)
DELAY, TAU = 0.10, 0.086


def run(v0, walk, ramp, key, a_key, alarm, dt=0.002, t_end=20.0):
    x = xmin = xmax = 0.0
    vw = v0                                     # wheel speed
    hist = []
    for i in range(int(t_end / dt)):
        t = i * dt
        t_key = alarm + key
        vb = v0 if t < t_key else max(0.0, v0 - a_key * (t - t_key))
        cmd = v0 if t < walk else max(0.0, v0 - ramp * (t - walk))
        hist.append(cmd)
        cmd_d = hist[max(0, len(hist) - 1 - int(DELAY / dt))]
        vw += (cmd_d - vw) * dt / TAU
        x += (vw - vb) * dt
        xmin, xmax = min(xmin, x), max(xmax, x)
    return xmax, -xmin


def envelope(walk, ramp, a_key, alarm, key):
    fwd = max(run(v, walk, ramp, key, a_key, alarm)[0] for v in SPEEDS)
    back = max(run(v, walk, ramp, key, a_key, alarm)[1] for v in SPEEDS)
    return fwd, back


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--walk', type=float, nargs='+', default=[2.0])
    ap.add_argument('--ramp', type=float, default=0.5)
    ap.add_argument('--a-key', type=float, nargs='+', default=[0.44, 0.8])
    ap.add_argument('--keys', type=float, nargs='+', default=[0.5, 1.0, 1.5, 2.0, 2.5, 3.0])
    a = ap.parse_args()
    print(f'cells: forward / rearward excursion [m], limits hood {FRONT} / rear {REAR}; ! = off the belt or into the hood')
    for walk in a.walk:
        for a_key in a.a_key:
            for alarm, what in ((0.5, 'estimate/controller fault'), (0.0, 'limit fault')):
                cells = []
                for key in a.keys:
                    f, b = envelope(walk, a.ramp, a_key, alarm, key)
                    cells.append(f'{key:.1f}s {f:.2f}/{max(b, 0):.2f}{"!" if f > FRONT or b > REAR else " "}')
                print(f'walk {walk:.1f} ramp {a.ramp:.2f} a_key {a_key:.2f} {what:26s} key after alarm: ' + '  '.join(cells))


if __name__ == '__main__':
    main()
