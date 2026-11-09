"""Speed-dependent (time-to-collision) front / rear limits of the safety supervisor (margins.ttc_time): a robot outside the
static 5 cm margin but moving toward the hood (or the rear end) faults early; standing still at the same place it does not;
with ttc_time 0 the static margins alone apply (behaviour before 9 Nov)."""
import os
import random
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu

from test_supervisor_fault_walk import play
from test_supervisor_latency import EXE, Harness

X_FRONT_10CM = 0.70 - 0.254 - 0.10      # footprint 10 cm from the hood (static estop margin 5 cm, warning 10 cm)
X_REAR_10CM = -0.70 + 0.254 + 0.10


def harness(ttc):
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    hh = Harness()
    hh.imu = hh.node.create_publisher(Imu, '/j100_0000/sensors/imu_0/data', 10)
    hh.teleop = hh.node.create_publisher(TwistStamped, '/j100_0000/joy_teleop/cmd_vel', 10)
    p = subprocess.Popen([EXE, '--ros-args', '-p', 'use_sim_time:=true', '-p', 'fault_mode:=walk', '-p', f'margins.ttc_time:={ttc}',
                          '-p', 'imu_topic:=/j100_0000/sensors/imu_0/data', '-p', 'teleop_topics:=[/j100_0000/joy_teleop/cmd_vel]',
                          '-p', 'setpoint.x:=0.03'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    play(hh, 1.0)
    return hh, p


def close(hh, p):
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


@pytest.fixture()
def h05():
    hh, p = harness(0.5)
    yield hh
    close(hh, p)


@pytest.fixture()
def h0():
    hh, p = harness(0.0)
    yield hh
    close(hh, p)


def faults(h, e0):
    return [e for e in h.events[e0:] if 'longitudinal_limit' in e]


def test_moving_toward_the_hood_faults_early(h05):
    e0 = len(h05.events)
    play(h05, 0.3, x=X_FRONT_10CM, vb=0.3, v_wheel=0.7)        # 0.4 m/s toward the hood: limit 0.05 + 0.2 m
    assert faults(h05, e0), h05.events[e0:]


def test_moving_toward_the_rear_faults_early(h05):
    e0 = len(h05.events)
    play(h05, 0.3, x=X_REAR_10CM, vb=0.3, v_wheel=0.0)         # 0.3 m/s toward the rear end
    assert faults(h05, e0), h05.events[e0:]


def test_standing_still_at_10cm_does_not_fault(h05):
    e0 = len(h05.events)
    play(h05, 0.5, x=X_FRONT_10CM, vb=0.3, v_wheel=0.3)        # ground speed 0
    assert not faults(h05, e0), h05.events[e0:]


def test_ttc_off_keeps_the_static_margins(h0):
    e0 = len(h0.events)
    play(h0, 0.5, x=X_FRONT_10CM, vb=0.3, v_wheel=0.7)
    assert not faults(h0, e0), h0.events[e0:]
