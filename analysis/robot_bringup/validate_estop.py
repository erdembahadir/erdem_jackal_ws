#!/usr/bin/env python3
"""Sim validation of the robot e-stop gate (docs/lab_results_20261028.md section 8: integrator windup, G2c lurch).

Same stack as validate_robot_launch.py (control_robot.launch.py on the headless sim).  The e-stop is simulated on the real topic:
/j100_0000/platform/emergency_stop, 1 Hz best effort as the robot publishes it.  The sim's twist_mux has the same e_stop lock as the
robot, so the wheels really stop.  The real station_keeping_console runs on a pty and its output is checked.

  gate on (default):
    refusal   engage with the e-stop on is refused, with the reason in the console
    G2c       engaged, belt 0, e-stop on, setpoint 35 mm ahead (robot 35 mm behind, as G2c), hold 4 s, release: no lurch
    running   engaged, belt 0.4 (the sim refuses below 1 km/h), e-stop on 1.2 s, release: output restarts from the wheel speed, robot returns, no fault
  --no-gate   the same G2c with estop_gate:=false: reproduces the windup and the lurch; the console flags the command without motion

  python3 analysis/robot_bringup/validate_estop.py [--no-gate]
Runs in the sim domain only.  Writes results/estop_<gate|nogate>_<time>.csv and the console output next to it.
"""
import argparse
import os
import pty
import re
import select
import subprocess
import sys
import time

import rclpy

from erdem_treadmill_msgs.msg import ControlDebug
from erdem_treadmill_msgs.srv import SetSetpoint
from validate_robot_launch import check, NS, OUT, Probe, start, stop, write_csv

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('validate_estop.py')   # never against the robot: sim_mode environment only

SP, BEHIND, BELT, ESTOP_TIME = 0.03, 0.035, 0.4, 1.2


class EstopProbe(Probe):
    def __init__(self):
        super().__init__()
        self.dbg = []
        self.n.create_subscription(ControlDebug, '/treadmill/control_debug', self.dbg.append, 100)
        self.console_fd = None
        self.console_text = b''

    def spin(self, seconds, label=''):
        end = time.time() + seconds
        while time.time() < end:
            super().spin(min(0.05, max(end - time.time(), 0.0)), label)
            self.read_console()

    def set_estop(self, on, label):
        self.estop = on
        self.estop_t = 0.0        # published on the next spin
        print(f'e-stop {"ON" if on else "released"} [{label}]', flush=True)

    def read_console(self):
        while self.console_fd is not None and select.select([self.console_fd], [], [], 0)[0]:
            try:
                data = os.read(self.console_fd, 65536)
            except OSError:
                return
            if not data:
                return
            self.console_text += data

    def console_lines(self):
        """Own lines of the console (replies, flags), without the status line redraws."""
        text = re.sub(r'\x1b\[[0-9;]*[A-Za-z]|\a', '', self.console_text.decode(errors='replace'))
        return [ln.strip() for ln in re.split(r'[\r\n]+', text) if re.match(r'\d\d:\d\d:\d\d ', ln)]

    def key(self, k):
        os.write(self.console_fd, k.encode())

    def since(self, t):
        return [row for row in self.rows if row[0] >= t]

    def debug_since(self, t):
        return [d for d in self.dbg if d.header.stamp.sec + 1e-9 * d.header.stamp.nanosec >= t]


def g2c(pr, ok, gate):
    """Engaged, belt 0: e-stop on, robot 35 mm behind the setpoint for 4 s, release."""
    pr.set_estop(True, 'G2c')
    pr.spin(0.5, 'estop')
    x_now = pr.pose()[1]
    r = pr.call(pr.setpoint, SetSetpoint.Request(x=x_now + BEHIND, y=0.0, yaw=0.0))
    sp = x_now + BEHIND
    print(f'setpoint {sp:+.3f}: robot {1e3 * BEHIND:.0f} mm behind, as in G2c ({r.message})', flush=True)
    t0 = pr.t()
    pr.spin(4.0, 'estop')
    held = pr.debug_since(t0)
    v_held, i_held = [d.v_cmd for d in held], [d.i_x for d in held]
    n_mux = pr.n_mux
    print(f'during the e-stop: v_cmd {min(v_held):+.3f} .. {max(v_held):+.3f} m/s, i_x {min(i_held):+.3f} .. {max(i_held):+.3f} m/s', flush=True)
    if gate:
        ok &= check(max(abs(v) for v in v_held) < 1e-9, 'command held at zero during the e-stop')
        ok &= check(max(i_held) - min(i_held) < 1e-9 and all(d.freeze for d in held), f'integrators frozen (i_x {i_held[0]:+.4f} m/s throughout)')
        ok &= check(pr.sup == 'normal', f'no hold / fault from the zero command (sup {pr.sup})')
        ok &= check(pr.cmd is not None and abs(pr.cmd.twist.linear.x) < 1e-9, 'supervisor output zero')
        ok &= check(not any('NO WHEEL MOTION' in ln for ln in pr.console_lines()), 'no false "no wheel motion" flag (command is zero)')
    else:
        print(f'windup reproduced: v_cmd reached {max(v_held):+.3f} m/s (G2c on the robot: 0.19)', flush=True)
        ok &= check(max(v_held) > 0.1, 'windup reproduced without the gate')
        ok &= check(any('NO WHEEL MOTION' in ln for ln in pr.console_lines()), 'console flags COMMAND BUT NO WHEEL MOTION')
    x_hold = pr.pose()[1]
    ok &= check(abs(x_hold - x_now) < 0.005, f'mux lock works in the sim: robot still during the e-stop ({1e3 * (x_hold - x_now):+.1f} mm)')
    pr.set_estop(False, 'G2c')
    t1 = pr.t()
    pr.spin(10.0, 'release')
    f = pr.since(t1)
    err = [row[1] - sp for row in f]
    overshoot = max(err)
    v_after = max(row[4] for row in f)
    # time back within 10 mm
    bad = [row[0] for row in f if abs(row[1] - sp) >= 0.010]
    settle = bad[-1] - t1 if bad else 0.0
    print(f'after the release: overshoot {1e3 * overshoot:+.1f} mm past the setpoint, peak command {v_after:+.3f} m/s, '
          f'back within 10 mm after {settle:.1f} s, final error {1e3 * err[-1]:+.1f} mm', flush=True)
    if gate:
        ok &= check(overshoot < 0.010, f'no lurch: overshoot {1e3 * overshoot:+.1f} mm (G2c on the robot: +67)')
        ok &= check(v_after < 0.12, f'peak command {v_after:.3f} m/s (P on 35 mm = {1.8 * BEHIND:.3f}, no windup on top)')
        ok &= check(abs(err[-1]) < 0.010, f'back at the setpoint: {1e3 * err[-1]:+.1f} mm')
    else:
        ok &= check(overshoot > 0.015, f'lurch reproduced without the gate: overshoot {1e3 * overshoot:+.1f} mm')
    r = pr.call(pr.setpoint, SetSetpoint.Request(x=SP, y=0.0, yaw=0.0))
    pr.spin(6.0, 'recentre')
    return ok


def running(pr, ok):
    """Belt running: short e-stop, the robot is carried back, release: the output starts from the wheel speed."""
    pr.set_belt(BELT)
    pr.spin(12.0, 'belt')
    ok &= check(pr.sup == 'normal' and pr.est.belt_speed > BELT - 0.05, f'belt {BELT} settled (sup {pr.sup}, vb_hat {pr.est.belt_speed:.3f})')
    pr.set_estop(True, 'belt running')
    pr.spin(ESTOP_TIME, 'estop_belt')      # the sim wheels keep the last command until the platform's command timeout, then stop
    x0 = pr.pose()[1]
    pr.set_estop(False, 'belt running')
    t1 = pr.t()
    wheel_at_release = pr.est.v_wheel
    pr.spin(0.2, 'release_belt')
    first = pr.since(t1)
    pr.spin(10.0, 'release_belt')
    f = pr.since(t1)
    v = [row[4] for row in first if row[4] == row[4]]
    print(f'release on the running belt: x at release {x0:+.3f} (setpoint {SP:+.3f}), wheel {wheel_at_release:+.3f} m/s, first outputs {[round(a, 3) for a in v[:4]]}', flush=True)
    ok &= check(x0 < SP - 0.05, f'the belt carried the robot back during the e-stop ({1e3 * (x0 - SP):+.0f} mm)')
    ok &= check(bool(v) and abs(wheel_at_release) < 0.1, f'wheels stopped by the e-stop ({wheel_at_release:+.3f} m/s) while the controller wants {BELT} + feedback')
    ok &= check(bool(v) and max(v) <= wheel_at_release + 0.5 * 0.2 + 0.03, f'output restarts from the wheel speed: max {max(v):.3f} m/s 0.2 s after the release (a_max 0.5)')
    ok &= check(pr.sup == 'normal', f'no fault after the release (sup {pr.sup})')
    err = abs(f[-1][1] - SP)
    over = max(row[1] for row in f) - SP
    ok &= check(err < 0.03, f'robot back at the setpoint on the running belt: {1e3 * err:.1f} mm; peak forward {1e3 * over:+.1f} mm')
    pr.set_belt(0.0)
    pr.spin(6.0, 'stop')
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--no-gate', action='store_true', help='estop_gate:=false: reproduce the windup')
    a = ap.parse_args()
    gate = not a.no_gate
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp' or os.environ.get('ROS_DOMAIN_ID') != '42':
        sys.exit('run in sim_mode (ROS_DOMAIN_ID 42, no zenoh): never against the robot')
    os.makedirs(OUT, exist_ok=True)
    tag = f'estop_{"gate" if gate else "nogate"}_{time.strftime("%H%M%S")}'
    sim = start(['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false', 'estimator:=true', 'x:=0.03'],
                os.path.join(OUT, f'{tag}_sim.log'))
    ctl = console = None
    ok = True
    try:
        rclpy.init()
        pr = EstopProbe()
        end = time.time() + 120
        while time.time() < end and not (pr.est and pr.est.valid):
            pr.spin(0.5)
        if not check(pr.est is not None and pr.est.valid, 'estimate valid (sim estimator, reference captured)'):
            return 1
        ctl = start(['ros2', 'launch', 'erdem_treadmill_control', 'control_robot.launch.py', f'robot_ns:={NS}', 'use_sim_time:=true',
                     'estop_request_topic:=/sim_validation/estop_request', f'estop_gate:={"true" if gate else "false"}'],
                    os.path.join(OUT, f'{tag}_control.log'))
        master, slave = pty.openpty()
        os.set_blocking(master, False)
        console = subprocess.Popen(['ros2', 'run', 'erdem_treadmill_tools', 'station_keeping_console', '--ros-args', '-p', f'robot_ns:={NS}',
                                    '-p', 'use_sim_time:=true'], stdin=slave, stdout=slave, stderr=slave, start_new_session=True)
        os.close(slave)
        pr.console_fd = master
        pr.spin(8.0)
        if gate:
            pr.set_estop(True, 'refusal')
            pr.spin(1.5)
            pr.key('e')
            pr.spin(1.5)
            lines = [ln for ln in pr.console_lines() if 'refused' in ln]
            print('console:', lines[:1], flush=True)
            ok &= check(pr.mode.startswith('disengaged'), f'engage refused with the e-stop on ({pr.mode[:70]!r})')
            ok &= check(any('e-stop is active' in ln for ln in lines), 'refusal reason printed in the console')
            ok &= check(pr.n_cmd == 0, 'nothing commanded')
            pr.set_estop(False, 'refusal')
            pr.spin(1.5)
        pr.key('e')
        pr.spin(4.0, 'engaged')
        ok &= check(pr.mode == 'engaged', f'engage with the e-stop off ({pr.mode[:60]!r})')
        ok = g2c(pr, ok, gate)
        if gate:
            ok = running(pr, ok)
        write_csv(pr, tag)
        pr.key('d')
        pr.spin(1.0)
        with open(os.path.join(OUT, f'{tag}_console.txt'), 'w') as fh:
            fh.write('\n'.join(pr.console_lines()) + '\n')
        print(f'{"ALL PASS" if ok else "SOME CHECKS FAILED"}: {tag}', flush=True)
        return 0 if ok else 1
    finally:
        stop(console)
        stop(ctl)
        stop(sim)
        subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)


if __name__ == '__main__':
    sys.exit(main())
