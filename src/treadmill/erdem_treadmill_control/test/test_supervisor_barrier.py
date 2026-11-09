"""Braking-distance barrier and rate-limit interval on the running safety supervisor: a faulty forward command near the hood is
capped at the barrier speed (also in fault_track), a stopped-wheel command near the rear end is raised, nothing changes
near the setpoint; a late command never allows a step larger than a_max x 20 ms."""
import os
import random
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu

from test_supervisor_fault_walk import out_after, play
from test_supervisor_latency import EXE, Harness

T_D, A_B, D_MIN, HALF = 0.25, 1.5, 0.05, 0.254


def v_allow(d):
    de = d - D_MIN
    return 0.0 if de <= 0 else A_B * ((T_D ** 2 + 2 * de / A_B) ** 0.5 - T_D)


@pytest.fixture()
def h():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    hh = Harness()
    hh.imu = hh.node.create_publisher(Imu, '/j100_0000/sensors/imu_0/data', 10)
    hh.teleop = hh.node.create_publisher(TwistStamped, '/j100_0000/joy_teleop/cmd_vel', 10)
    p = subprocess.Popen([EXE, '--ros-args', '-p', 'use_sim_time:=true', '-p', 'fault_mode:=walk', '-p', 'limits.a_max:=1.9',
                          '-p', 'limits.v_max:=1.0', '-p', 'imu_topic:=/j100_0000/sensors/imu_0/data',
                          '-p', 'teleop_topics:=[/j100_0000/joy_teleop/cmd_vel]', '-p', 'setpoint.x:=0.03'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    play(hh, 1.0)
    yield hh
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


def test_forward_command_capped_near_the_hood(h):
    x = 0.70 - HALF - 0.12                                   # 12 cm from the hood (no limit fault yet)
    n0 = len(h.out)
    play(h, 1.0, x=x, vb=0.278, v_wheel=0.278, cmd=0.95)
    top = max(v for t, v, _ in out_after(h, n0))
    assert top <= 0.278 + v_allow(0.12) + 1e-6, top
    assert any(e.startswith('barrier,hood') for e in h.events), h.events


def test_capped_in_fault_track_too(h):
    x = 0.70 - HALF - 0.04                                   # inside the 5 cm limit -> fault_track
    play(h, 0.2, x=x, vb=0.278, v_wheel=0.278)
    assert h.status[-1] == 'fault_track', h.status[-5:]
    n0 = len(h.out)
    play(h, 1.0, x=x, vb=0.278, v_wheel=0.278, cmd=0.95)
    top = max(v for t, v, _ in out_after(h, n0)[5:])
    assert top <= 0.278 + v_allow(0.04) + 1e-6, top


def test_stopped_wheels_raised_near_the_rear_end(h):
    x = -0.70 + HALF + 0.12
    n0 = len(h.out)
    play(h, 1.0, x=x, vb=0.278, v_wheel=0.0, cmd=0.0)
    low = min(v for t, v, _ in out_after(h, n0)[-20:])
    assert low >= 0.278 - v_allow(0.12) - 1e-6, low


def test_no_barrier_near_the_setpoint(h):
    e0 = len(h.events)
    play(h, 1.0, x=0.03, vb=0.278, v_wheel=0.278, cmd=0.6)
    assert not [e for e in h.events[e0:] if e.startswith('barrier')], h.events[e0:]


def test_late_command_does_not_enlarge_the_step(h):
    n0 = len(h.out)
    play(h, 0.6, cmd=0.9, step=0.03)                         # commands 30 ms apart: steps stay <= 1.9 x 0.02
    o = out_after(h, n0)
    steps = [abs(b[1] - a[1]) for a, b in zip(o, o[1:])]
    assert max(steps) <= 1.9 * 0.02 + 1e-9, max(steps)
