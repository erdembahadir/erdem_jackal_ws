"""fault_mode walk (real robot): on a fault the robot keeps walking at the belt-speed estimate with the gyro heading hold for
fault_walk_time after the fault started, then ramps to zero; teleop ends the walk; a short hold recovers without a fault.

Starts the real safety_supervisor (fault_mode walk, robot limits) with a controlled /clock; the test plays the controller, the
estimator (belt speed 0.3), the platform gyro and a teleop input."""
import os
import random
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu

from test_supervisor_latency import EXE, Harness

WALK, RAMP, A_MAX = 3.0, 0.5, 0.5


@pytest.fixture()
def h():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    hh = Harness()
    hh.imu = hh.node.create_publisher(Imu, '/j100_0000/sensors/imu_0/data', 10)
    hh.teleop = hh.node.create_publisher(TwistStamped, '/j100_0000/joy_teleop/cmd_vel', 10)
    p = subprocess.Popen([EXE, '--ros-args', '-p', 'use_sim_time:=true', '-p', 'fault_mode:=walk',
                          '-p', f'fault_walk_time:={WALK}', '-p', f'fault_ramp_decel:={RAMP}', '-p', f'limits.a_max:={A_MAX}',
                          '-p', 'limits.w_max:=0.5', '-p', 'imu_topic:=/j100_0000/sensors/imu_0/data',
                          '-p', 'teleop_topics:=[/j100_0000/joy_teleop/cmd_vel]'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    play(hh, 1.0)                                       # active, output 0.3 (= belt speed: steady station keeping)
    yield hh
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


def play(h, seconds, est=True, cmd=True, x=0.0, gyro=0.0, teleop=False, step=0.01):
    """Advance sim time; record (t, v, w, status) of every output."""
    t1 = h.t + seconds
    while h.t < t1 - 1e-9:
        h.set_clock(h.t + step)
        if est:
            h.estimate(x)
        if cmd:
            h.command(0.3)
        g = Imu()
        g.angular_velocity.z = gyro
        h.imu.publish(g)
        if teleop:
            h.teleop.publish(TwistStamped())
        h.spin(0.02)
    h.spin(0.2)


def out_after(h, n0):
    return [(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.linear.x, m.twist.angular.z) for m in h.out[n0:]]


def test_estimate_dropout_walks_then_ramps(h):
    n0, e0 = len(h.out), len(h.events)
    t0 = h.t
    play(h, 0.4, est=False)                             # estimate stale after 0.3 s -> hold (recoverable)
    play(h, 0.6, est=False)                             # beyond hold_time 0.5 s -> fault, walk continues
    assert 'estop,hold_timeout_lidar_outage' in h.events[e0:], h.events[e0:]
    assert 'fault_walk,hold_timeout_lidar_outage' in h.events[e0:], h.events[e0:]
    assert h.status[-1] == 'fault_walk'
    play(h, 3.0, est=False)
    o = out_after(h, n0)
    t_hold = t0 + 0.3
    walking = [v for t, v, _ in o if t < t_hold + WALK - 0.05]
    assert min(walking) > 0.3 - 1e-6, 'robot slowed down during the walk'
    assert 'fault_ramp,hold_timeout_lidar_outage' in h.events[e0:] or 'fault_stopped,hold_timeout_lidar_outage' in h.events[e0:]
    play(h, 1.0, est=False)
    o = out_after(h, n0)
    assert abs(o[-1][1]) < 1e-6, 'not at zero after the ramp'
    ramp = [(t, v) for t, v, _ in o if t > t_hold + WALK + 0.05 and v > 0.01]
    if len(ramp) > 1:                                   # ramp rate = fault_ramp_decel
        rate = (ramp[0][1] - ramp[-1][1]) / (ramp[-1][0] - ramp[0][0])
        assert abs(rate - RAMP) < 0.05, rate
    assert h.status[-1] == 'fault_stopped'


def test_short_dropout_recovers_without_fault(h):
    e0 = len(h.events)
    play(h, 0.45, est=False)                            # hold for ~0.15 s
    play(h, 0.5)
    assert 'hold,lidar_outage' in h.events[e0:] and 'resume,lidar_outage' in h.events[e0:], h.events[e0:]
    assert not [e for e in h.events[e0:] if e.startswith(('estop', 'fault'))], h.events[e0:]


def test_limit_walks_immediately(h):
    n0, e0 = len(h.out), len(h.events)
    play(h, 0.2, x=0.40)                                # hood margin 0.046 < 0.05
    assert 'estop,longitudinal_limit' in h.events[e0:] and 'fault_walk,longitudinal_limit' in h.events[e0:], h.events[e0:]
    play(h, 2.0, x=0.40)
    assert min(v for _, v, _ in out_after(h, n0)) > 0.3 - 1e-6
    play(h, 2.0, x=0.40)
    assert h.status[-1] in ('fault_ramp', 'fault_stopped')


def test_controller_silent_walks(h):
    e0 = len(h.events)
    play(h, 1.0, cmd=False)
    assert 'fault_walk,hold_timeout_watchdog' in h.events[e0:], h.events[e0:]


def test_gyro_heading_hold(h):
    n0 = len(h.out)
    play(h, 0.2, x=0.40, gyro=0.2)                      # fault, then the robot turns left at 0.2 rad/s (disturbance)
    play(h, 1.0, x=0.40, gyro=0.2)
    w = [w for _, _, w in out_after(h, n0)][-10:]
    assert max(w) < -0.1, f'no heading correction against the gyro: {w}'


def test_teleop_ends_the_walk(h):
    n0, e0 = len(h.out), len(h.events)
    play(h, 0.5, x=0.40)
    play(h, 0.1, x=0.40, teleop=True)
    assert 'fault_teleop,longitudinal_limit' in h.events[e0:], h.events[e0:]
    play(h, 1.5, x=0.40)
    assert abs(out_after(h, n0)[-1][1]) < 1e-6
    assert h.status[-1] == 'fault_teleop'
