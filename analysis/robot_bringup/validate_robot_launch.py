#!/usr/bin/env python3
"""Sim validation of the REAL-robot launch files (docs/BRINGUP.md item 7) before the robot.

Starts the headless sim with the estimator (sim config) and, on top, control_robot.launch.py with the namespace switched to the
sim robot (robot_ns:=j100_0000 use_sim_time:=true) and the estop request pointed away from the simulated belt, so the belt keeps
running on a fault like the real one.  Then, as the operator would:

  wiring    supervisor output on /j100_0000/cmd_vel, mux output, controller starts disengaged, supervisor in monitor
  G1        engage with the belt at 0, 10 s
  G2/G3     belt G2_BELT (sim_constants.py, above the sim's minimum) 20 s, 0.4 m/s 20 s (|x|, |y| error from ground truth); fails if the sim belt never
            reaches the commanded speed (/treadmill/state, evaluation only)
  case      dropout: SIGSTOP the lidar_localizer (estimate invalid) -> hold -> fault walk -> ramp; "safety key" = belt to 0
              key_delay s after the fault latched (sim belt decel 0.5 m/s^2, real 0.14)
            limit: setpoint moved toward the hood until the supervisor limit fires; key pulled the same way
            teleop: limit fault, then a joy_teleop message ends the fault phase
            lateral: a y push (Gazebo wrench) to the side limit with the estimate valid -> fault_track keeps station keeping
              (steers back to y = 0) until the "key" stops the belt -> fault_stopped

  python3 analysis/robot_bringup/validate_robot_launch.py --case dropout|limit|teleop [--belt 0.4] [--key-delay 1.0] [--controller smc]
Runs in the sim domain (sim_mode: ROS_DOMAIN_ID 42, localhost, no zenoh).  Writes a CSV of ground truth / commands per case.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool

from erdem_treadmill_msgs.msg import TreadmillEstimate, TreadmillState
from erdem_treadmill_msgs.srv import SetController, SetSetpoint
from erdem_treadmill_sim.ground_truth import GroundTruth
from sim_constants import BELT_REACHED_TOL, G2_BELT

NS = 'j100_0000'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')


class Probe:
    def __init__(self):
        self.n = rclpy.create_node('robot_launch_validation', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.gt = GroundTruth([f'{NS}/robot'])
        self.est, self.sup, self.mode, self.events = None, '', '', []
        self.cmd, self.mux = None, None
        self.belt_state = None
        self.n_cmd = self.n_mux = 0
        self.n.create_subscription(TreadmillEstimate, '/treadmill/estimate', lambda m: setattr(self, 'est', m), 10)
        self.n.create_subscription(String, '/treadmill/supervisor_status', lambda m: setattr(self, 'sup', m.data), 10)
        self.n.create_subscription(String, '/treadmill/supervisor_event', lambda m: self.events.append((self.t(), m.data)), 50)
        self.n.create_subscription(String, '/treadmill/controller/status', lambda m: setattr(self, 'mode', m.data), LATCHED)
        self.n.create_subscription(TreadmillState, '/treadmill/state', lambda m: setattr(self, 'belt_state', m.speed), 10)
        self.n.create_subscription(TwistStamped, f'/{NS}/cmd_vel', self.on_cmd, 10)
        self.n.create_subscription(TwistStamped, f'/{NS}/platform/cmd_vel', self.on_mux, 10)
        self.belt = self.n.create_publisher(Float64, '/treadmill/cmd_speed', 10)
        self.teleop = self.n.create_publisher(TwistStamped, f'/{NS}/joy_teleop/cmd_vel', 10)
        self.engage = self.n.create_client(SetBool, '/treadmill/controller/engage')
        self.setpoint = self.n.create_client(SetSetpoint, '/controller_node/set_setpoint')
        self.rows = []
        # the sim has no platform e-stop publisher: released, 1 Hz best effort as the robot (engage needs its state)
        self.estop_pub = self.n.create_publisher(Bool, f'/{NS}/platform/emergency_stop', qos_profile_sensor_data)
        self.estop = False
        self.estop_t = 0.0

    def on_cmd(self, m):
        self.cmd, self.n_cmd = m, self.n_cmd + 1

    def on_mux(self, m):
        self.mux, self.n_mux = m, self.n_mux + 1

    def t(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        g = self.gt.latest(f'{NS}/robot')
        if g is None:
            return None
        w, x, y, z = g[2]
        return g[0], g[1][0], g[1][1], math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def spin(self, seconds, label=''):
        end = time.time() + seconds
        while time.time() < end:
            if time.time() - self.estop_t >= 1.0:
                self.estop_pub.publish(Bool(data=self.estop))
                self.estop_t = time.time()
            rclpy.spin_once(self.n, timeout_sec=0.02)
            p = self.pose()
            if p and (not self.rows or p[0] - self.rows[-1][0] >= 0.02):
                v = self.cmd.twist.linear.x if self.cmd else float('nan')
                w = self.cmd.twist.angular.z if self.cmd else float('nan')
                self.rows.append((p[0], p[1], p[2], p[3], v, w, self.sup, label))

    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            sys.exit(f'service {client.srv_name} not available')
        f = client.call_async(req)
        end = time.time() + timeout
        while not f.done() and time.time() < end:
            self.spin(0.05)
        return f.result()

    def set_belt(self, v):
        for _ in range(3):
            self.belt.publish(Float64(data=float(v)))
            self.spin(0.05)

    def errors(self, since, x0=0.03):
        r = [row for row in self.rows if row[0] >= since]
        return max(abs(row[1] - x0) for row in r), max(abs(row[2]) for row in r)


def start(cmd, log):
    return subprocess.Popen(cmd, stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def check(ok, text):
    print(('PASS ' if ok else 'FAIL ') + text, flush=True)
    return ok


def write_csv(pr, tag):
    with open(os.path.join(OUT, f'{tag}.csv'), 'w') as fh:
        fh.write('t,x,y,yaw,v_cmd,w_cmd,supervisor,phase\n')
        for row in pr.rows:
            fh.write(','.join(f'{c:.4f}' if isinstance(c, float) else str(c) for c in row) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--case', choices=['dropout', 'limit', 'teleop', 'lateral', 'none'], default='dropout')
    ap.add_argument('--ekf-lidar-offset', type=float, default=None,
                    help='set the sim EKF lidar_time_offset (e.g. -0.19 reproduces the real robot misalignment)')
    ap.add_argument('--push', type=float, default=100.0, help='lateral: y force [N]')
    ap.add_argument('--push-time', type=float, default=0.6, help='lateral: push duration [s]')
    ap.add_argument('--belt', type=float, default=0.4)
    ap.add_argument('--controller', default='pid', help='controller plugin selected (~/set_controller) before engaging')
    ap.add_argument('--g2-belt', type=float, default=G2_BELT, help='G2 belt speed; the sim rejects anything below speed.min_kmh of treadmill.yaml')
    ap.add_argument('--key-delay', type=float, default=1.0, help='s from the fault alarm to the belt stop command')
    a = ap.parse_args()
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp' or os.environ.get('ROS_DOMAIN_ID') != '42':
        sys.exit('run in sim_mode (ROS_DOMAIN_ID 42, no zenoh): never against the robot')
    os.makedirs(OUT, exist_ok=True)
    tag = f'{a.case}_{a.belt:.3f}_{a.controller}_{time.strftime("%H%M%S")}'
    sim = start(['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false', 'estimator:=true',
                 'x:=0.03'], os.path.join(OUT, f'{tag}_sim.log'))
    ctl = None
    ok = True
    try:
        rclpy.init()
        pr = Probe()
        end = time.time() + 120
        while time.time() < end and not (pr.est and pr.est.valid):
            pr.spin(0.5)
        if not check(pr.est is not None and pr.est.valid, 'estimate valid (sim estimator, reference captured)'):
            return 1
        if a.ekf_lidar_offset is not None:
            r = subprocess.run(['ros2', 'param', 'set', '/treadmill_ekf', 'lidar_time_offset', str(a.ekf_lidar_offset)],
                               capture_output=True, text=True, timeout=30)
            print(f'EKF lidar_time_offset {a.ekf_lidar_offset:+.3f}: {r.stdout.strip() or r.stderr.strip()}', flush=True)
        ctl = start(['ros2', 'launch', 'erdem_treadmill_control', 'control_robot.launch.py', f'robot_ns:={NS}', 'use_sim_time:=true',
                     'estop_request_topic:=/sim_validation/estop_request'], os.path.join(OUT, f'{tag}_control.log'))
        pr.spin(6.0)
        # wiring
        ok &= check(pr.mode.startswith('disengaged'), f'controller starts disengaged ({pr.mode!r})')
        ok &= check(pr.sup == 'monitor', f'supervisor monitors while disengaged ({pr.sup!r})')
        ok &= check(pr.n_cmd == 0, f'no supervisor output while disengaged ({pr.n_cmd} msgs on /{NS}/cmd_vel)')
        if a.controller != 'pid':
            r = pr.call(pr.n.create_client(SetController, '/controller_node/set_controller'), SetController.Request(name=a.controller))
            ok &= check(r.success, f'controller {a.controller}: {r.message}')
        # G1: engage with the belt at 0
        r = pr.call(pr.engage, SetBool.Request(data=True))
        ok &= check(r.success, f'engage: {r.message}')
        t1 = pr.t()
        pr.spin(10.0, 'G1')
        ex, ey = pr.errors(t1)
        ok &= check(pr.n_cmd > 100 and pr.n_mux > 100, f'output wired: {pr.n_cmd} on /{NS}/cmd_vel, {pr.n_mux} on platform/cmd_vel (mux)')
        ok &= check(ex < 0.10 and ey < 0.05, f'G1 belt 0, 10 s: max |x err| {1e3 * ex:.1f} mm, |y| {1e3 * ey:.1f} mm')
        for v, secs, gate in ((a.g2_belt, 20.0, 'G2'), (a.belt, 20.0, 'G3')):
            pr.set_belt(v)
            pr.spin(8.0, gate + '_settle')
            ok &= check(pr.belt_state is not None and abs(pr.belt_state - v) < BELT_REACHED_TOL, f'{gate} belt reached the commanded {v:.3f} m/s (sim state {pr.belt_state})')
            t1 = pr.t()
            pr.spin(secs - 8.0, gate)
            ex, ey = pr.errors(t1)
            ok &= check(ex < 0.10 and ey < 0.05 and pr.sup == 'normal',
                        f'{gate} belt {v:.3f}: max |x err| {1e3 * ex:.1f} mm, |y| {1e3 * ey:.1f} mm, sup {pr.sup}')
        if a.case == 'none':
            g = [row for row in pr.rows if row[7] in ('G2', 'G3')]
            v = np.array([row[4] for row in g if row[7] == 'G3'])
            print(f'G3 v_cmd std {v.std():.4f} m/s', flush=True)
            write_csv(pr, tag)
            print(f'{"ALL PASS" if ok else "SOME CHECKS FAILED"}: {tag}', flush=True)
            return 0 if ok else 1
        # fault case
        t_case = pr.t()
        stopped = None
        if a.case == 'dropout':
            loc = subprocess.run(['pgrep', '-f', 'lib/erdem_treadmill_estimator/lidar_localizer'], capture_output=True, text=True)
            pids = [int(p) for p in loc.stdout.split()]
            for p in pids:
                os.kill(p, signal.SIGSTOP)
            stopped = pids
            print(f'lidar_localizer stopped (SIGSTOP {pids}): estimate goes invalid', flush=True)
        elif a.case == 'lateral':
            from gz.msgs10.entity_pb2 import Entity
            from gz.msgs10.entity_wrench_pb2 import EntityWrench
            wr = pr.gt.gz.advertise('/world/lab_treadmill/wrench/persistent', EntityWrench)
            cl = pr.gt.gz.advertise('/world/lab_treadmill/wrench/clear', Entity)
            pr.spin(1.0, 'push')
            w = EntityWrench()
            w.entity.name = f'{NS}/robot::base_link'
            w.entity.type = Entity.LINK
            w.wrench.force.y = -a.push
            wr.publish(w)
            pr.spin(a.push_time, 'push')
            e = Entity()
            e.name, e.type = f'{NS}/robot::base_link', Entity.LINK
            cl.publish(e)
            print(f'y push {-a.push:.0f} N for {a.push_time:.2f} s', flush=True)
        else:
            r = pr.call(pr.setpoint, SetSetpoint.Request(x=0.45, y=0.0, yaw=0.0))
            print(f'setpoint -> x 0.45 (toward the hood): {r.message}', flush=True)
        t_fault = None
        end = time.time() + 30
        while time.time() < end and t_fault is None:
            pr.spin(0.05, 'fault')
            if pr.sup.startswith('fault'):
                t_fault = pr.t()
        write_csv(pr, tag)
        if not check(t_fault is not None, f'fault latched ({[e for _, e in pr.events if e.startswith(("hold", "estop", "fault"))]})'):
            return 1
        if a.case == 'teleop':
            pr.spin(0.5, 'fault')
            for _ in range(10):
                pr.teleop.publish(TwistStamped())
                pr.spin(0.05, 'teleop')
        pr.spin(a.key_delay, 'fault')
        pr.set_belt(0.0)                            # the operator pulls the safety key
        t_key = pr.t()
        print(f'"safety key" pulled {t_key - t_fault:.2f} s after the alarm', flush=True)
        pr.spin(12.0, 'after_key')
        f = [row for row in pr.rows if row[0] >= t_case]
        xs = [row[1] for row in f]
        walk = [row for row in f if row[6] == 'fault_walk']
        phases = [e for t, e in pr.events if t >= t_case - 1]
        print('events:', phases, flush=True)
        if a.case == 'dropout':
            ok &= check(any(e.startswith('fault_walk') for e in phases), 'fault walk entered')
        if a.case == 'teleop':
            ok &= check(any(e.startswith('fault_teleop') for e in phases), 'teleop ended the fault phase')
        elif a.case in ('limit', 'lateral'):
            ok &= check(any(e.startswith('fault_track') for e in phases), 'fault_track entered (estimate valid)')
            ok &= check(not any(e.startswith(('fault_walk', 'fault_ramp')) for e in phases), 'no open-loop walk / ramp')
            ok &= check(any(e.startswith('fault_stopped') for e in phases), 'fault_stopped after the belt stopped')
            after = [row for row in f if row[0] > t_fault + 3.0]
            if a.case == 'lateral' and after:
                ok &= check(max(abs(row[2]) for row in after) < 0.03, f'steered back: max |y| 3 s after the fault {1e3 * max(abs(row[2]) for row in after):.1f} mm')
        else:
            ok &= check(any(e.startswith(('fault_ramp', 'fault_stopped')) for e in phases), 'walk ended, ramp to zero')
            if walk:
                ok &= check(min(row[4] for row in walk) > 0.25, f'walk speed >= belt estimate: min v {min(row[4] for row in walk):.3f}')
        ok &= check(abs(pr.cmd.twist.linear.x) < 1e-3, f'final command zero ({pr.cmd.twist.linear.x:.3f})')
        rear = min(xs) - 0.254 - (-0.70)
        front = 0.70 - (max(xs) + 0.254)
        ok &= check(rear > 0 and front > 0,
                    f'robot stayed on the belt: x range {min(xs):+.3f} .. {max(xs):+.3f} m; margins rear {rear:+.3f} hood {front:+.3f} m')
        write_csv(pr, tag)
        print(f'{"ALL PASS" if ok else "SOME CHECKS FAILED"}: {tag}', flush=True)
        if stopped:
            for p in stopped:
                os.kill(p, signal.SIGCONT)
        return 0 if ok else 1
    finally:
        stop(ctl)
        stop(sim)
        subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)


if __name__ == '__main__':
    sys.exit(main())
