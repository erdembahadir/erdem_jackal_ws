"""controller_node with the robot configs and a controlled /clock: the plugin list parameter, switching to the SMC and the
ADRC, and ~/set_setpoint keeping the integrators (reset only on engage).  The test plays the estimator."""
import os
import random
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate
from erdem_treadmill_msgs.srv import SetController, SetSetpoint

SP = 0.03


class Rig:
    def __init__(self):
        self.n = rclpy.create_node('setpoint_plugins_test')
        self.clock = self.n.create_publisher(Clock, '/clock', 10)
        self.est = self.n.create_publisher(TreadmillEstimate, '/treadmill/estimate', 10)
        self.dbg = []
        self.n.create_subscription(ControlDebug, '/treadmill/control_debug', self.dbg.append, 200)
        self.t = 100.0

    def play(self, seconds, x=SP, y=0.0, vb=0.0, step=0.01):
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t += step
            c = Clock()
            c.clock.sec, c.clock.nanosec = int(self.t), int(round((self.t % 1) * 1e9))
            self.clock.publish(c)
            e = TreadmillEstimate()
            e.x, e.y, e.belt_speed, e.v_wheel, e.valid = x, y, vb, vb, True
            self.est.publish(e)
            end_w = time.time() + 0.01
            while time.time() < end_w:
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


def start(extra=()):
    prefix = os.path.join(get_package_prefix('erdem_treadmill_control'), 'lib', 'erdem_treadmill_control')
    share = os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config')
    args = ['--params-file', os.path.join(share, 'control.yaml'), '--params-file', os.path.join(share, 'control_robot.yaml'),
            '-p', 'use_sim_time:=true'] + list(extra)
    return subprocess.Popen([os.path.join(prefix, 'controller_node'), '--ros-args'] + args,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


@pytest.fixture()
def rig():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    r = Rig()
    p = start()
    time.sleep(2.0)
    r.play(0.5)
    yield r
    p.terminate()
    p.wait(timeout=10)
    r.n.destroy_node()
    rclpy.shutdown()


def last(r, since):
    d = [m for m in r.dbg if m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 > since]
    assert d, 'no control_debug'
    return d


def test_setpoint_keeps_pid_integrator(rig):
    off = 0.02                                                       # robot 20 mm behind the setpoint, belt running
    kw = dict(x=SP - off, vb=0.30)
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True), **kw).success
    rig.play(3.0, **kw)
    i_before = last(rig, rig.t - 0.1)[-1].i_x
    assert abs(i_before) > 0.01, f'integrator did not build up ({i_before})'
    rig.dbg.clear()
    t_step = rig.t
    res = rig.call(SetSetpoint, '/controller_node/set_setpoint', SetSetpoint.Request(x=SP + 0.05, y=0.0, yaw=0.0), **kw)
    assert res.success
    rig.play(0.2, **kw)
    after = last(rig, t_step)
    # no reset: the integrator continues from its value (it moves by ki * e * dt per cycle, nowhere near 0 in 0.2 s)
    assert abs(after[0].i_x - i_before) < 0.01, f'i_x {i_before:.4f} -> {after[0].i_x:.4f}: reset on set_setpoint'
    assert abs(after[-1].ex - (-off - 0.05)) < 1e-6


def test_engage_resets_the_integrator(rig):
    kw = dict(x=SP - 0.02, vb=0.30)
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True), **kw).success
    rig.play(3.0, **kw)
    assert abs(last(rig, rig.t - 0.1)[-1].i_x) > 0.01
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=False), **kw).success
    rig.play(0.2, **kw)
    rig.dbg.clear()
    t_eng = rig.t
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True), **kw).success
    rig.play(0.1, **kw)
    assert abs(last(rig, t_eng)[0].i_x) < 0.002


def test_switch_to_smc_and_its_surface_keeps_its_integral(rig):
    kw = dict(x=SP - 0.01, vb=0.30)
    assert rig.call(SetController, '/controller_node/set_controller', SetController.Request(name='smc'), **kw).success
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True), **kw).success
    rig.play(1.0, **kw)
    d = last(rig, rig.t - 0.1)
    assert d[-1].controller == 'smc' and d[-1].mode == 'run'
    assert d[-1].v_cmd > d[-1].ff                                  # behind the setpoint: wheels faster than the belt
    s_before = d[-1].d_x                                            # SMC: d_x = longitudinal surface s_x
    rig.dbg.clear()
    t_step = rig.t
    assert rig.call(SetSetpoint, '/controller_node/set_setpoint', SetSetpoint.Request(x=SP + 0.05, y=0.0, yaw=0.0), **kw).success
    rig.play(0.04, **kw)
    s_after = last(rig, t_step)[-1].d_x               # the last cycle: the service is surely applied by then
    # sig is kept, so s_x = ex + lam sig jumps by the error change (-0.05), plus lam * ex * t of integration (< 3 mm here);
    # a reset would instead put s_x back to 0 (the surface is re-initialised on the error)
    assert abs((s_after - s_before) - (-0.05)) < 0.003, f's_x {s_before:.4f} -> {s_after:.4f}'


def test_switch_to_adrc_and_setpoint_step_leaves_its_observer_alone(rig):
    kw = dict(x=SP - 0.01, vb=0.30)
    assert rig.call(SetController, '/controller_node/set_controller', SetController.Request(name='adrc'), **kw).success
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True), **kw).success
    rig.play(1.0, **kw)
    d = last(rig, rig.t - 0.1)
    assert d[-1].controller == 'adrc' and d[-1].mode == 'run'
    assert d[-1].v_cmd > d[-1].ff                                  # behind the setpoint: wheels faster than the belt
    z2_before, ex_hat_before = d[-1].i_x, d[-1].d_x                 # ADRC: i_x = z2x, d_x = z1x - sp_x
    rig.dbg.clear()
    t_step = rig.t
    assert rig.call(SetSetpoint, '/controller_node/set_setpoint', SetSetpoint.Request(x=SP + 0.05, y=0.0, yaw=0.0), **kw).success
    rig.play(0.04, **kw)
    a = last(rig, t_step)[-1]
    # 2-DOF: the ESO runs on the absolute x, so its disturbance estimate does not see the step (it moves only by its own slow
    # dynamics, << 2 mm/s here) and its estimate of ex moves by the setpoint change (-0.05)
    assert abs(a.i_x - z2_before) < 0.002, f'z2x {z2_before:.4f} -> {a.i_x:.4f}'
    assert abs((a.d_x - ex_hat_before) - (-0.05)) < 0.003, f'z1x - sp {ex_hat_before:.4f} -> {a.d_x:.4f}'


def test_unknown_controller_refused(rig):
    res = rig.call(SetController, '/controller_node/set_controller', SetController.Request(name='mpc'))
    assert not res.success


def test_plugin_list_parameter():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    p = start(['-p', 'plugins:=[pid]'])
    try:
        out, _ = p.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        p.terminate()
        out, _ = p.communicate(timeout=10)
    assert "controller plugin 'pid'" in out and "controller plugin 'smc'" not in out
    p = start(['-p', 'plugins:=[pid, ff_only, mine]'])
    out, _ = p.communicate(timeout=10)
    assert p.returncode != 0 and "has no class: set mine.plugin" in out


def test_unsafe_setpoint_refused_with_reason(rig):
    kw = dict(x=SP, vb=0.30)
    assert rig.call(SetBool, '/treadmill/controller/engage', SetBool.Request(data=True), **kw).success
    rig.play(0.5, **kw)
    res = rig.call(SetSetpoint, '/controller_node/set_setpoint', SetSetpoint.Request(x=0.45, y=0.0, yaw=0.0), **kw)
    assert not res.success and 'from the hood' in res.message, res.message
    res = rig.call(SetSetpoint, '/controller_node/set_setpoint', SetSetpoint.Request(x=SP, y=0.03, yaw=0.0), **kw)
    assert not res.success and 'side edge' in res.message, res.message
    rig.dbg.clear()
    rig.play(0.2, **kw)
    assert abs(last(rig, rig.t - 0.15)[-1].ex) < 1e-9, 'setpoint changed by a refused request'
    # protocol setpoints are accepted
    for x, y in ((SP + 0.05, 0.0), (SP, 0.01), (SP, 0.0)):
        assert rig.call(SetSetpoint, '/controller_node/set_setpoint', SetSetpoint.Request(x=x, y=y, yaw=0.0), **kw).success


def test_unsafe_configured_setpoint_refuses_to_start():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    p = start(['-p', 'setpoint.x:=0.40'])
    try:
        out, _ = p.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        p.terminate()
        out, _ = p.communicate(timeout=10)
        raise AssertionError('controller_node started with an unsafe setpoint')
    assert p.returncode != 0 and 'configured setpoint refused' in out, out[-500:]
