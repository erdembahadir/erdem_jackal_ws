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
            limit: protocol setpoint step x +0.05 (accepted), unsafe setpoints x 0.45 / y 0.03 (must be refused by
              ~/set_setpoint: footprint inside the warning margin), then the supervisor's estimate drifts toward the hood
              (relay offset ramp, test-only) until its longitudinal limit fires -> fault_track keeps station keeping on the
              protocol setpoint; key pulled the same way
            teleop: station keeping on the running belt, the operator takes the joystick (neutral for --teleop-time s: the worst
              case, the wheels stop) and lets go; the supervisor must keep the robot on the belt (estop teleop_release ->
              fault_track, fallback station keeping) until the "key" stops the belt --release-key-delay s later -> fault_stopped
            jump: the controller reads the estimate through a relay (estimate_topic, test-only) whose x jumps by +30 mm
              and back (estimate valid): jump detected, re-entry window, feedback rate-limited; no fault
            blip: lidar_localizer paused 0.45 s (estimate invalid ~0.2 s < hold_time): supervisor hold -> resume, no fault,
              re-entry from zero feedback, rate-limited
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

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate, TreadmillState
from erdem_treadmill_msgs.srv import SetController, SetSetpoint
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from erdem_treadmill_sim.ground_truth import GroundTruth
from sim_constants import BELT_REACHED_TOL, G2_BELT

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('validate_robot_launch.py')   # never against the robot: sim_mode environment only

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
        self.n.create_subscription(TreadmillEstimate, '/treadmill/estimate', self.on_est, 10)
        # jump case: relay of the estimate with an x offset; the controller is pointed at it (estimate_topic, test-only)
        self.relay = self.n.create_publisher(TreadmillEstimate, '/sim_validation/estimate', 10)
        self.relay_dx = 0.0
        self.dbg = []
        self.n.create_subscription(ControlDebug, '/treadmill/control_debug', self.dbg.append, 200)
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

    def on_est(self, m):
        self.est = m
        r = TreadmillEstimate()
        r.header, r.x, r.y, r.yaw, r.covariance = m.header, m.x + self.relay_dx, m.y, m.yaw, m.covariance
        r.belt_speed, r.belt_speed_variance, r.valid, r.lidar_age = m.belt_speed, m.belt_speed_variance, m.valid, m.lidar_age
        r.v_wheel, r.gyro_bias, r.icp_fitness, r.icp_eigenvalues = m.v_wheel, m.gyro_bias, m.icp_fitness, m.icp_eigenvalues
        self.relay.publish(r)

    def set_string_param(self, node, name, value):
        """SetParameters through the probe (it keeps spinning, so the relay keeps publishing; a blocking `ros2 param set`
        subprocess would starve the relay and look like an estimate outage)"""
        cli = self.n.create_client(SetParameters, f'{node}/set_parameters')
        req = SetParameters.Request()
        req.parameters = [ParamMsg(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value))]
        r = self.call(cli, req)
        return r is not None and all(x.successful for x in r.results)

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


def feedback_steps(dbg, rate=0.1):
    """inside re-entry windows: the largest change of the feedback part of the wheel speed (v_cmd - ff) per cycle, as a
    fraction of what the re-entry rate allows over that cycle's dt (from the debug stamps: sim-clock cycles are not all
    20 ms), and the number of re-entry cycles.  A fraction <= 1 means rate-limited."""
    worst, n, prev, tprev = 0.0, 0, None, None
    for d in dbg:
        t = d.header.stamp.sec + 1e-9 * d.header.stamp.nanosec
        if d.mode not in ('run', 'low_speed'):
            prev, tprev = 0.0, None       # no feedback applied while held: re-entry restarts from zero
            continue
        u = d.v_cmd - d.ff
        if d.reentry:
            n += 1
            if prev is not None:
                dt = (t - tprev) if tprev is not None else 0.02
                worst = max(worst, abs(u - prev) / (rate * dt + 1e-9))
        prev, tprev = u, t
    return worst, n


def teleop_case(a, pr, ok, tag):
    """the operator takes the joystick on the running belt and lets go: the supervisor keeps the robot on the belt"""
    t_case = pr.t()
    ok &= check(pr.sup == 'normal', f'station keeping before the teleop (supervisor {pr.sup!r})')
    t0 = time.time()
    while time.time() - t0 < a.teleop_time:
        pr.teleop.publish(TwistStamped())          # joystick neutral: the worst case, the wheels stop on the running belt
        pr.spin(0.05, 'teleop')
    pr.spin(0.3, 'teleop')
    ok &= check(pr.mode.startswith('disengaged'), f'controller disengaged by the teleop ({pr.mode!r})')
    t_rel = pr.t()
    pr.spin(a.release_key_delay, 'released')       # nobody pulls the key yet
    ev = [e for t, e in pr.events if t >= t_case]
    print('events after the release:', ev, flush=True)
    ok &= check('estop,teleop_release' in ev and 'fault_track,teleop_release' in ev,
                'teleop released on the running belt -> fault_track (station keeping continues)')
    ok &= check(pr.sup == 'fault_track', f'still station keeping {a.release_key_delay:.1f} s after the release ({pr.sup!r})')
    pr.set_belt(0.0)                               # the operator pulls the safety key
    pr.spin(12.0, 'after_key')
    ev = [e for t, e in pr.events if t >= t_case]
    ok &= check(any(e.startswith('fault_stopped') for e in ev), f'fault_stopped after the belt stopped ({ev})')
    ok &= check(abs(pr.cmd.twist.linear.x) < 1e-3, f'final command zero ({pr.cmd.twist.linear.x:.3f})')
    xs = [row[1] for row in pr.rows if row[0] >= t_case]
    rear = min(xs) - 0.254 - (-0.70)
    front = 0.70 - (max(xs) + 0.254)
    ok &= check(rear > 0 and front > 0,
                f'robot stayed on the belt: x range {min(xs):+.3f} .. {max(xs):+.3f} m; margins rear {rear:+.3f} hood {front:+.3f} m')
    after = [row for row in pr.rows if t_rel + 2.0 <= row[0] <= t_rel + a.release_key_delay]
    if after:
        print(f'x after the release (+2 s .. key): {min(r[1] for r in after):+.3f} .. {max(r[1] for r in after):+.3f} m', flush=True)
    write_csv(pr, tag)
    print(f'{"ALL PASS" if ok else "SOME CHECKS FAILED"}: {tag}', flush=True)
    return 0 if ok else 1


def recovery_case(a, pr, ok, tag):
    """jump / blip: the estimate jumps (valid) or is lost briefly; the controller must re-enter rate-limited, no fault."""
    t_case = pr.t()
    n_dbg = len(pr.dbg)
    jumps0 = pr.dbg[-1].jump_count if pr.dbg else 0
    stopped = []
    if a.case == 'jump':
        ok &= check(pr.set_string_param('/controller_node', 'estimate_topic', '/sim_validation/estimate'), 'controller reads the relay')
        pr.spin(3.0, 'relay')
        ok &= check(pr.sup == 'normal', f'relay in the loop, no jump yet: supervisor {pr.sup!r}')
        pr.relay_dx = 0.03
        pr.spin(6.0, 'jump')
        pr.relay_dx = 0.0
        pr.spin(6.0, 'jump_back')
        pr.set_string_param('/controller_node', 'estimate_topic', '/treadmill/estimate')
        jumps = pr.dbg[-1].jump_count - jumps0
        ok &= check(jumps >= 2, f'both jumps detected by the controller (jump_count +{jumps})')
        ev = [e for t, e in pr.events if t >= t_case]
        ok &= check(not ev, f'no supervisor event at all (the estimate stayed valid): {ev}')
    else:
        loc = subprocess.run(['pgrep', '-f', 'lib/erdem_treadmill_estimator/lidar_localizer'], capture_output=True, text=True)
        stopped = [int(p) for p in loc.stdout.split()]
        for p in stopped:
            os.kill(p, signal.SIGSTOP)
        t0 = time.time()
        while time.time() - t0 < 0.45:
            pr.spin(0.01, 'blip')
        for p in stopped:
            os.kill(p, signal.SIGCONT)
        print(f'lidar_localizer paused {time.time() - t0:.2f} s', flush=True)
        pr.spin(6.0, 'resume')
        ev = [e for t, e in pr.events if t >= t_case]
        ok &= check(any(e.startswith('hold') for e in ev) and any(e.startswith('resume') for e in ev),
                    f'supervisor hold -> resume ({ev})')
    seg = pr.dbg[n_dbg:]
    worst, nre = feedback_steps(seg)
    ok &= check(nre >= 15, f're-entry window active ({nre} cycles)')
    ok &= check(worst <= 1.0 + 1e-3, f'feedback rate-limited in re-entry: largest step {worst:.3f} x reentry_rate_x * dt')
    ev = [e for t, e in pr.events if t >= t_case]
    ok &= check(not any(e.startswith(('estop', 'fault')) for e in ev) and pr.sup == 'normal',
                f'no fault, supervisor {pr.sup!r} (events {ev})')
    # planned end: console STOP, the robot follows the belt down
    pr.set_belt(0.0)
    pr.spin(8.0, 'stop')
    f = [row for row in pr.rows if row[0] >= t_case]
    xs = [row[1] for row in f]
    ys = [row[2] for row in f]
    ok &= check(max(abs(x - 0.03) for x in xs) < 0.10 and max(abs(y) for y in ys) < 0.02,
                f'robot near the setpoint throughout (true pose): max |x err| {1e3 * max(abs(x - 0.03) for x in xs):.1f} mm, '
                f'|y| {1e3 * max(abs(y) for y in ys):.1f} mm')
    write_csv(pr, tag)
    print(f'{"ALL PASS" if ok else "SOME CHECKS FAILED"}: {tag}', flush=True)
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--case', choices=['dropout', 'limit', 'teleop', 'lateral', 'jump', 'blip', 'none'], default='dropout')
    ap.add_argument('--ekf-lidar-offset', type=float, default=None,
                    help='set the sim EKF lidar_time_offset (e.g. -0.19 reproduces the real robot misalignment)')
    ap.add_argument('--push', type=float, default=100.0, help='lateral: y force [N]')
    ap.add_argument('--push-time', type=float, default=0.6, help='lateral: push duration [s]')
    ap.add_argument('--belt', type=float, default=0.4)
    ap.add_argument('--teleop-time', type=float, default=0.5, help='teleop: joystick held neutral for this long [s]')
    ap.add_argument('--release-key-delay', type=float, default=3.0, help='teleop: key pulled this long after the release [s]')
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
        # discovery of the freshly started nodes can take a few s under load: wait for their first status messages
        t_up = time.time()
        while time.time() - t_up < 20.0 and not (pr.sup and pr.mode):
            pr.spin(0.2)
        print(f'control nodes discovered after {time.time() - t_up:.1f} s', flush=True)
        pr.spin(2.0)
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
        if a.case in ('jump', 'blip'):
            return recovery_case(a, pr, ok, tag)
        if a.case == 'teleop':
            return teleop_case(a, pr, ok, tag)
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
            # protocol-realistic setpoint: the comparison protocol's x step (accepted)
            r = pr.call(pr.setpoint, SetSetpoint.Request(x=0.08, y=0.0, yaw=0.0))
            ok &= check(r.success, f'protocol setpoint x 0.08 accepted ({r.message})')
            pr.spin(4.0, 'setpoint')
            # unsafe setpoint: footprint inside the supervisor's warning margin to the hood -> must be refused
            r = pr.call(pr.setpoint, SetSetpoint.Request(x=0.45, y=0.0, yaw=0.0))
            ok &= check(not r.success and 'hood' in r.message, f'unsafe setpoint x 0.45 refused: {r.message!r}')
            r = pr.call(pr.setpoint, SetSetpoint.Request(x=0.03, y=0.03, yaw=0.0))
            ok &= check(not r.success and 'side edge' in r.message, f'unsafe setpoint y 0.03 refused: {r.message!r}')
            # the limit is triggered by the supervisor's estimate drifting toward the hood: it reads the estimate through the
            # relay (estimate_topic, test-only), whose x offset ramps at 0.1 m/s until the supervisor faults; the offset then
            # stays.  The robot itself stays on the protocol setpoint.  A physical push is not usable: the sim localizer loses
            # track under a shove (6 Nov).
            ok &= check(pr.sup == 'normal', f'supervisor normal before the trigger ({pr.sup!r})')
            # only the supervisor reads the drifting relay: the controller keeps the true estimate and holds the robot on the
            # protocol setpoint (were it on the relay too, it would cancel the drift by moving the robot backwards)
            ok &= check(pr.set_string_param('/safety_supervisor', 'estimate_topic', '/sim_validation/estimate'),
                        'supervisor reads the relay')
            pr.spin(2.0, 'relay')
            ok &= check(pr.sup == 'normal', f'relay in the loop, no fault before the drift ({pr.sup!r})')
            t_drift = time.time()
            while time.time() - t_drift < 8.0 and pr.sup == 'normal':
                pr.relay_dx = 0.1 * (time.time() - t_drift)
                pr.spin(0.01, 'drift')
            print(f'estimate drift +{pr.relay_dx:.3f} m toward the hood in {time.time() - t_drift:.2f} s '
                  f'(supervisor {pr.sup!r})', flush=True)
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
