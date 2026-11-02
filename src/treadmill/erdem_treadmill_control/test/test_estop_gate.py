"""Robot e-stop gate, real controller_node + safety_supervisor with a controlled /clock.  The test plays the estimator and the e-stop
topic (best effort, as the platform publishes it).  Engage refused while active or unknown; while engaged: zero command, integrators
frozen; after the release: integrators reset and the supervisor output starts from the current wheel speed."""
import os
import random
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate

ESTOP = '/j100_0000/platform/emergency_stop'
SP = 0.03


class Rig:
    def __init__(self):
        self.n = rclpy.create_node('estop_gate_test')
        self.clock = self.n.create_publisher(Clock, '/clock', 10)
        self.est = self.n.create_publisher(TreadmillEstimate, '/treadmill/estimate', 10)
        self.estop = self.n.create_publisher(Bool, ESTOP, qos_profile_sensor_data)
        self.engage = self.n.create_client(SetBool, '/treadmill/controller/engage')
        self.dbg, self.out, self.mode, self.sup = [], [], '', ''
        self.n.create_subscription(ControlDebug, '/treadmill/control_debug', self.dbg.append, 100)
        self.n.create_subscription(TwistStamped, '/j100_0000/cmd_vel', self.out.append, 100)
        self.n.create_subscription(String, '/treadmill/supervisor_status', lambda m: setattr(self, 'sup', m.data), 10)
        self.t = 100.0

    def play(self, seconds, x=SP, vb=0.0, v_wheel=0.0, estop=None, step=0.01):
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t += step
            c = Clock()
            c.clock.sec, c.clock.nanosec = int(self.t), int(round((self.t % 1) * 1e9))
            self.clock.publish(c)
            e = TreadmillEstimate()
            e.x, e.belt_speed, e.v_wheel, e.valid = x, vb, v_wheel, True
            self.est.publish(e)
            if estop is not None:
                self.estop.publish(Bool(data=estop))
            self.drain(0.01)
        self.drain(0.15)

    def drain(self, wall):
        end = time.time() + wall
        while time.time() < end:
            rclpy.spin_once(self.n, timeout_sec=0.002)

    def call_engage(self, on, **kw):
        assert self.engage.wait_for_service(timeout_sec=5.0)
        f = self.engage.call_async(SetBool.Request(data=on))
        for _ in range(200):
            self.play(0.01, **kw)
            if f.done():
                return f.result()
        raise AssertionError('no engage reply')


@pytest.fixture()
def rig():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    r = Rig()
    prefix = os.path.join(get_package_prefix('erdem_treadmill_control'), 'lib', 'erdem_treadmill_control')
    share = os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config')
    cfg = ['--params-file', os.path.join(share, 'control.yaml'), '--params-file', os.path.join(share, 'control_robot.yaml')]
    args = cfg + ['-p', 'use_sim_time:=true', '-p', f'platform_estop_topic:={ESTOP}']
    procs = [subprocess.Popen([os.path.join(prefix, exe), '--ros-args'] + args, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
             for exe in ('controller_node', 'safety_supervisor')]
    time.sleep(2.0)
    r.play(0.5, estop=None)
    yield r
    for p in procs:
        p.terminate()
        p.wait(timeout=5)
    r.n.destroy_node()
    rclpy.shutdown()


def test_engage_refused_until_estop_known_and_off(rig):
    res = rig.call_engage(True)
    assert not res.success and 'state unknown' in res.message, res.message
    rig.play(0.5, estop=True)
    res = rig.call_engage(True, estop=True)
    assert not res.success and 'e-stop is active' in res.message and 'release' in res.message, res.message
    rig.play(0.5, estop=False)
    res = rig.call_engage(True, estop=False)
    assert res.success, res.message


def test_freeze_zero_command_and_bumpless_restart(rig):
    rig.play(0.5, estop=False)
    assert rig.call_engage(True, estop=False).success
    rig.play(1.0, x=SP - 0.035, estop=False)            # integrating on a real error
    assert rig.sup == 'normal'
    assert rig.dbg[-1].i_x != 0.0
    i_before = rig.dbg[-1].i_x

    rig.play(0.3, x=SP - 0.035, estop=True)
    n_d, n_o = len(rig.dbg), len(rig.out)
    rig.play(4.0, x=SP - 0.035, estop=True)             # G2c: 4 s, robot 35 mm behind
    held = rig.dbg[n_d:]
    assert len(held) > 100
    assert all(d.mode == 'platform_estop' and d.freeze and d.v_cmd == 0.0 and d.w_cmd == 0.0 for d in held)
    assert all(m.twist.linear.x == 0.0 and m.twist.angular.z == 0.0 for m in rig.out[n_o:]), 'supervisor output not zero'
    assert rig.sup == 'normal', 'a zero command must not trip the watchdog'
    # the old behaviour: 4 s x 1.0 x 0.035 = 0.14 m/s of windup
    assert len({d.i_x for d in held}) == 1, 'integrator moved during the e-stop'
    assert abs(held[0].i_x - i_before) < 0.01

    n_d, n_o = len(rig.dbg), len(rig.out)
    rig.play(0.4, x=SP - 0.035, estop=False)            # release: inside the 0.5 s re-entry
    after = [d for d in rig.dbg[n_d:] if d.mode != 'platform_estop']
    assert after and after[0].reentry
    assert abs(after[0].i_x) < 0.01, f'integrator not reset: {after[0].i_x}'
    # first PID command: feedback rate-limited from zero (0.1 m/s^2), no wound-up 0.19 m/s
    assert max(abs(d.v_cmd) for d in after) < 0.06
    out = [m.twist.linear.x for m in rig.out[n_o:]]
    assert max(abs(v) for v in out) < 0.06


def test_restart_starts_from_the_wheel_speed_on_a_running_belt(rig):
    rig.play(0.5, estop=False)
    assert rig.call_engage(True, estop=False, vb=0.3, v_wheel=0.3).success
    rig.play(2.0, vb=0.3, v_wheel=0.3, estop=False)
    assert rig.out[-1].twist.linear.x > 0.25
    rig.play(0.5, vb=0.3, v_wheel=0.0, estop=True)
    assert rig.out[-1].twist.linear.x == 0.0
    n_o = len(rig.out)
    rig.play(0.2, vb=0.3, v_wheel=0.0, estop=False)     # controller asks for the belt speed at once, wheels are at 0
    v = [m.twist.linear.x for m in rig.out[n_o:]]
    assert v and v[0] < 0.03, f'first output {v[0]} is not the wheel speed'
    assert all(b - a <= 0.5 * 0.02 + 1e-6 for a, b in zip(v, v[1:])), 'acceleration limit violated'
    assert 0.0 < v[-1] < 0.15
