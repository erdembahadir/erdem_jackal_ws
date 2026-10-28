"""fault_mode walk (real robot).  Estimate valid at the fault (limit, silent controller): fault_track, station keeping continues with
no time limit (controller command, or the fallback law when the controller is silent) until the belt is seen stopped.  Estimate
invalid: open-loop walk at the last belt-speed estimate for fault_walk_time with the heading held at the setpoint yaw, then ramp to
zero.  Teleop ends any phase; a short hold recovers without a fault.

Starts the real safety_supervisor (fault_mode walk, robot limits) with a controlled /clock; the test plays the controller, the
estimator, the platform gyro and a teleop input."""
import math
import os
import random
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu

from erdem_treadmill_msgs.msg import TreadmillEstimate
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
                          '-p', 'teleop_topics:=[/j100_0000/joy_teleop/cmd_vel]', '-p', 'setpoint.x:=0.03'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    play(hh, 1.0)                                       # active, output 0.3 (= belt speed: steady station keeping)
    yield hh
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


def estimate(h, x, y, yaw, vb, v_wheel):
    e = TreadmillEstimate()
    e.x, e.y, e.yaw, e.belt_speed, e.v_wheel, e.valid = x, y, yaw, vb, v_wheel, True
    e.header.stamp.sec, e.header.stamp.nanosec = int(h.t), int((h.t % 1) * 1e9)
    h.est.publish(e)


def play(h, seconds, est=True, cmd=0.3, x=0.03, y=0.0, yaw=0.0, vb=0.3, v_wheel=0.3, gyro=0.0, teleop=False, step=0.01):
    """Advance sim time; cmd None = controller silent."""
    t1 = h.t + seconds
    while h.t < t1 - 1e-9:
        h.set_clock(h.t + step)
        if est:
            estimate(h, x, y, yaw, vb, v_wheel)
        if cmd is not None:
            h.command(cmd)
        g = Imu()
        g.angular_velocity.z = gyro
        h.imu.publish(g)
        if teleop:
            h.teleop.publish(TwistStamped())
        h.spin(0.02)
    h.spin(0.2)


def out_after(h, n0):
    return [(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.linear.x, m.twist.angular.z) for m in h.out[n0:]]


def faults(h, e0):
    return [e for e in h.events[e0:] if e.startswith(('estop', 'fault'))]


def test_estimate_dropout_walks_then_ramps(h):
    n0, e0 = len(h.out), len(h.events)
    t0 = h.t
    play(h, 0.4, est=False)                             # estimate stale after 0.3 s -> hold (recoverable)
    play(h, 0.6, est=False)                             # beyond hold_time 0.5 s -> fault, open-loop walk
    assert 'fault_walk,hold_timeout_lidar_outage' in h.events[e0:], h.events[e0:]
    assert h.status[-1] == 'fault_walk'
    play(h, 3.0, est=False)
    o = out_after(h, n0)
    walking = [v for t, v, _ in o if t < t0 + 0.3 + WALK - 0.05]
    assert min(walking) > 0.3 - 1e-6, 'robot slowed down during the walk'
    play(h, 1.0, est=False)
    o = out_after(h, n0)
    assert abs(o[-1][1]) < 1e-6, 'not at zero after the ramp'
    ramp = [(t, v) for t, v, _ in o if t > t0 + 0.3 + WALK + 0.05 and v > 0.01]
    if len(ramp) > 1:
        rate = (ramp[0][1] - ramp[-1][1]) / (ramp[-1][0] - ramp[0][0])
        assert abs(rate - RAMP) < 0.05, rate
    assert h.status[-1] == 'fault_stopped'


def test_short_dropout_recovers_without_fault(h):
    e0 = len(h.events)
    play(h, 0.45, est=False)
    play(h, 0.5)
    assert 'hold,lidar_outage' in h.events[e0:] and 'resume,lidar_outage' in h.events[e0:], h.events[e0:]
    assert not faults(h, e0), h.events[e0:]


def test_lateral_limit_keeps_station_keeping(h):
    """The G2 case: a push to the side edge with the estimate valid must not stop the robot on the running belt."""
    n0, e0 = len(h.out), len(h.events)
    play(h, 0.2, y=0.045)                               # side margin 0.25 - 0.215 - 0.045 < 0.005
    assert 'estop,lateral_limit' in h.events[e0:] and 'fault_track,lateral_limit' in h.events[e0:], h.events[e0:]
    play(h, 5.0, y=0.045, cmd=0.31)                     # far beyond fault_walk_time: still forwarding the controller
    assert h.status[-1] == 'fault_track'
    o = out_after(h, n0)
    assert all(abs(v - 0.31) < 0.02 for t, v, _ in o[-50:]), 'controller command not forwarded during fault_track'
    assert not [e for e in h.events[e0:] if e.startswith(('fault_walk', 'fault_ramp', 'fault_stopped'))], h.events[e0:]


def test_fault_track_ends_when_the_belt_stops(h):
    e0 = len(h.events)
    play(h, 0.2, x=0.40)                                # hood limit -> fault_track
    assert 'fault_track,longitudinal_limit' in h.events[e0:], h.events[e0:]
    play(h, 0.8, x=0.40, vb=0.0, v_wheel=0.0, cmd=0.0)  # belt and wheels stopped, but < belt_stop_time
    assert h.status[-1] == 'fault_track'
    play(h, 0.5, x=0.40, vb=0.0, v_wheel=0.0, cmd=0.0)
    assert 'fault_stopped,longitudinal_limit' in h.events[e0:], h.events[e0:]
    play(h, 0.5, x=0.40, vb=0.3, v_wheel=0.3, cmd=0.3)  # latched: no restart by itself
    assert h.status[-1] == 'fault_stopped'


def test_silent_controller_uses_the_fallback_law(h):
    n0, e0 = len(h.out), len(h.events)
    play(h, 1.0, cmd=None, x=0.08, y=0.01, yaw=0.0)     # watchdog -> hold -> fault with a valid estimate
    assert 'fault_track,hold_timeout_watchdog' in h.events[e0:], h.events[e0:]
    play(h, 1.0, cmd=None, x=0.08, y=0.01, yaw=0.0)
    t, v, w = out_after(h, n0)[-1]
    assert abs(v - (0.3 - 1.0 * 0.05)) < 0.01, v        # fallback: v = vb - kp (x - x_sp)
    assert w < -0.01, w                                  # steers toward y = 0 (y > 0 -> turn right)


def test_walk_holds_the_setpoint_yaw(h):
    """G2: the walk held the heading the push had produced.  Now: last valid estimate yaw 0.1 rad -> turn back toward 0."""
    n0, e0 = len(h.out), len(h.events)
    play(h, 0.3, yaw=0.1)
    play(h, 1.0, est=False)                             # dropout -> walk
    assert h.status[-1] == 'fault_walk', h.status[-1]
    w = [w for _, _, w in out_after(h, n0)][-5:]
    assert max(w) < -0.05, f'walk does not turn back to the setpoint yaw: {w}'


def test_walk_returns_to_tracking_when_the_estimate_is_back(h):
    e0 = len(h.events)
    play(h, 1.0, est=False)
    assert h.status[-1] == 'fault_walk'
    play(h, 0.3)
    assert h.status[-1] == 'fault_track', h.status[-1]


def test_teleop_ends_the_fault(h):
    n0, e0 = len(h.out), len(h.events)
    play(h, 0.5, x=0.40)
    play(h, 0.1, x=0.40, teleop=True)
    assert 'fault_teleop,longitudinal_limit' in h.events[e0:], h.events[e0:]
    play(h, 1.5, x=0.40)
    assert abs(out_after(h, n0)[-1][1]) < 1e-6
    assert h.status[-1] == 'fault_teleop'
