"""Hardening of every controller plugin (PID, SMC and ADRC), real controller_node + safety_supervisor with the robot configs and a
controlled /clock; the test plays the estimator.

  estimate jump   the estimate jumps 30 mm (stays valid) -> jump detected, re-entry window, feedback moves at most
                  reentry_rate_x * dt per cycle
  hold -> resume  the estimate is invalid for 0.3 s (< hold_time 0.5 s) -> supervisor hold, no fault; integral state kept
                  (no compute during the outage); on resume the feedback restarts from zero at the re-entry rate
"""
import os
import random
import subprocess
import time

import pytest
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import SetBool

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate
from erdem_treadmill_msgs.srv import SetController

SP = 0.03
VB = 0.30
DT = 0.02                      # controller cycle (rate 50)
RATE_X = 0.1                   # reentry_rate_x [m/s^2], the same for every plugin (test_smc_config.py)
STEP = RATE_X * DT + 1e-6      # largest feedback change per cycle inside the re-entry window


class Rig:
    def __init__(self):
        self.n = rclpy.create_node('hardening_test')
        self.clock = self.n.create_publisher(Clock, '/clock', 10)
        self.est = self.n.create_publisher(TreadmillEstimate, '/treadmill/estimate', 10)
        self.dbg, self.sup_seen = [], []
        self.sup = ''
        self.n.create_subscription(ControlDebug, '/treadmill/control_debug', self.dbg.append, 500)
        self.n.create_subscription(String, '/treadmill/supervisor_status', self.on_sup, 50)
        self.t = 100.0

    def on_sup(self, m):
        self.sup = m.data
        self.sup_seen.append(m.data)

    def play(self, seconds, x=SP, valid=True, step=0.01):
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t += step
            c = Clock()
            c.clock.sec, c.clock.nanosec = int(self.t), int(round((self.t % 1) * 1e9))
            self.clock.publish(c)
            e = TreadmillEstimate()
            e.x, e.belt_speed, e.v_wheel, e.valid = x, VB, VB, valid
            self.est.publish(e)
            w = time.time() + 0.01
            while time.time() < w:
                rclpy.spin_once(self.n, timeout_sec=0.002)

    def call(self, srv_type, name, req, **kw):
        cli = self.n.create_client(srv_type, name)
        assert cli.wait_for_service(timeout_sec=5.0), name
        f = cli.call_async(req)
        for _ in range(300):
            self.play(0.01, **kw)
            if f.done():
                return f.result()
        raise AssertionError(f'no reply from {name}')


@pytest.fixture(params=['pid', 'smc', 'adrc'])
def rig(request):
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    r = Rig()
    prefix = os.path.join(get_package_prefix('erdem_treadmill_control'), 'lib', 'erdem_treadmill_control')
    share = os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config')
    args = ['--params-file', os.path.join(share, 'control.yaml'), '--params-file', os.path.join(share, 'control_robot.yaml'),
            '-p', 'use_sim_time:=true']
    procs = [subprocess.Popen([os.path.join(prefix, exe), '--ros-args'] + args, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
             for exe in ('controller_node', 'safety_supervisor')]
    time.sleep(2.0)
    r.play(0.5)
    assert r.call(SetController, '/controller_node/set_controller', SetController.Request(name=request.param)).success
    assert r.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True)).success
    r.ctrl = request.param
    yield r
    for p in procs:
        p.terminate()
        p.wait(timeout=5)
    r.n.destroy_node()
    rclpy.shutdown()


def u(d):
    return d.v_cmd - d.ff          # feedback part of the wheel speed (yaw 0)


def run_cycles(dbg):
    return [d for d in dbg if d.mode in ('run', 'low_speed')]


def test_estimate_jump_is_rate_limited(rig):
    rig.play(2.5)                                   # bumpless window of the engage over, steady at the setpoint
    d0 = run_cycles(rig.dbg)
    assert d0 and d0[-1].controller == rig.ctrl and not d0[-1].reentry
    jumps0 = d0[-1].jump_count
    n = len(rig.dbg)
    rig.play(1.0, x=SP + 0.03)                      # 30 mm jump (> jump_position 20 mm), estimate stays valid
    after = run_cycles(rig.dbg[n:])
    assert after[-1].jump_count == jumps0 + 1, 'jump not detected'
    win = [d for d in after if d.reentry]
    assert len(win) >= 15, f'no re-entry window ({len(win)} cycles)'
    us = [u(d0[-1])] + [u(d) for d in win]
    worst = max(abs(b - a) for a, b in zip(us, us[1:]))
    assert worst <= STEP, f'{rig.ctrl}: feedback moved {worst:.5f} m/s in one cycle (limit {STEP:.5f})'
    if rig.ctrl == 'adrc':
        # the ADRC re-initialises its observer at the jumped measurement, so its law asks only wc_x * 30 mm (smaller than
        # what 10 rate-limited steps allow): the feedback must reach that, toward the error
        wc = yaml.safe_load(open(os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config',
                                               'control.yaml')))['controller_node']['ros__parameters']['adrc']['wc_x']
        assert us[-1] - us[0] < -0.9 * wc * 0.03, f'ADRC feedback {us[0]:.4f} -> {us[-1]:.4f}, expected about {-wc * 0.03:.4f}'
    else:
        assert abs(us[-1] - us[0]) > 10 * RATE_X * DT * 0.9, 'feedback did not move toward the jumped error'
    assert rig.sup == 'normal'


def test_hold_then_resume(rig):
    rig.play(2.5, x=SP - 0.01)                      # 10 mm behind: integral state builds up
    before = run_cycles(rig.dbg)[-1]
    assert abs(u(before)) > 0.004
    n, ns = len(rig.dbg), len(rig.sup_seen)
    rig.play(0.3, x=SP - 0.01, valid=False)         # outage shorter than hold_time
    rig.play(1.0, x=SP - 0.01)
    assert 'hold' in rig.sup_seen[ns:], f'supervisor never held: {set(rig.sup_seen[ns:])}'
    assert rig.sup == 'normal' and not any(s.startswith(('estop', 'fault')) for s in rig.sup_seen[ns:])
    seg = rig.dbg[n:]
    inv = [i for i, d in enumerate(seg) if d.mode == 'invalid']
    assert inv, 'the controller never saw the outage'
    resumed = run_cycles(seg[inv[-1] + 1:])          # cycles after the outage (a cycle or two before it may still run)
    assert resumed and resumed[0].reentry, 'no re-entry after the hold'
    assert abs(u(resumed[0])) <= STEP, f'first feedback after resume {u(resumed[0]):.4f} m/s, not from zero'
    us = [0.0] + [u(d) for d in resumed if d.reentry]
    assert max(abs(b - a) for a, b in zip(us, us[1:])) <= STEP
    # integral state kept across the hold: PID i_x; SMC s_x = ex + lam sig with the same ex (d_x); ADRC the disturbance
    # estimate z2x (i_x)
    key = 'd_x' if rig.ctrl == 'smc' else 'i_x'
    k0, k1 = getattr(before, key), getattr(resumed[0], key)
    assert abs(k1 - k0) < 0.002, f'{rig.ctrl} {key} {k0:.4f} -> {k1:.4f} across the hold'
