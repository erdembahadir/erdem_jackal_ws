"""Event-driven supervisor: the added latency is < 1 ms of sim time and the timer still works as a watchdog.

Starts only the real safety_supervisor with use_sim_time:=true and a controlled /clock; the test plays the controller (/treadmill/cmd_vel_raw)
and the estimator.  With the clock frozen the timer cannot fire, so an output stamped with the current clock value can only come from the
command callback (zero sim time added)."""
import os
import random
import subprocess
import tempfile
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from erdem_treadmill_msgs.msg import TreadmillEstimate

EXE = os.path.join(get_package_prefix('erdem_treadmill_control'), 'lib', 'erdem_treadmill_control', 'safety_supervisor')


class Harness:

    def __init__(self):
        self.node = rclpy.create_node('sup_latency_test')
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.est = self.node.create_publisher(TreadmillEstimate, '/treadmill/estimate', 10)
        self.raw = self.node.create_publisher(TwistStamped, '/treadmill/cmd_vel_raw', 10)
        self.out, self.events, self.status = [], [], []
        self.node.create_subscription(TwistStamped, '/j100_0000/cmd_vel', lambda m: self.out.append(m), 100)
        self.node.create_subscription(String, '/treadmill/supervisor_event', lambda m: self.events.append(m.data), 50)
        self.node.create_subscription(String, '/treadmill/supervisor_status', lambda m: self.status.append(m.data), 100)
        self.t = 0.0

    def set_clock(self, t):
        self.t = t
        c = Clock()
        c.clock.sec, c.clock.nanosec = int(t), int(round((t % 1) * 1e9))
        self.clock.publish(c)

    def estimate(self, x=0.0, y=0.0, yaw=0.0):
        e = TreadmillEstimate()
        e.x, e.y, e.yaw = x, y, yaw
        e.header.stamp.sec, e.header.stamp.nanosec = int(self.t), int((self.t % 1) * 1e9)
        e.valid, e.belt_speed = True, 0.3
        self.est.publish(e)

    def command(self, v):
        m = TwistStamped()
        m.twist.linear.x = v
        self.raw.publish(m)

    def spin(self, wall):
        end = time.time() + wall
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def run(self, t1, step=0.01, v=None):
        while self.t < t1 - 1e-9:
            self.set_clock(self.t + step)
            self.estimate()
            if v is not None:
                self.command(v)
            self.spin(0.02)
        self.spin(0.3)


@pytest.fixture(scope='module')
def h():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    hh = Harness()
    log = tempfile.NamedTemporaryFile('w', suffix='_supervisor.log', delete=False)
    p = subprocess.Popen([EXE, '--ros-args', '-p', 'use_sim_time:=true'], stdout=log, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    hh.run(101.0, v=0.3)                                   # supervisor active, steady output 0.3
    yield hh
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


def test_command_forwarded_on_arrival(h):
    h.run(h.t + 0.5, v=0.3)
    h.set_clock(h.t + 0.01)                                # clock now frozen at t1
    t1 = h.t
    h.estimate()
    h.spin(0.1)
    n0 = len(h.out)
    h.command(0.28)                                        # |dv| 0.02 > a_max * dt = 0.01: expect 0.29 after one 10 ms step; use stamp + order
    h.spin(0.3)                                            # the clock does not advance: the timer cannot fire
    new = h.out[n0:]
    assert new, 'no output without a clock advance: the command is not forwarded on arrival'
    stamp = new[0].header.stamp.sec + new[0].header.stamp.nanosec * 1e-9
    assert abs(stamp - t1) < 1e-3, f'output stamped {stamp - t1:.4f} s after the command'
    assert new[0].twist.linear.x < 0.3 - 1e-6, 'output does not reflect the new command (previous one forwarded)'


def test_no_added_latency_when_the_timer_fires_first(h):
    """Worst phase: every command arrives after the supervisor timer already ran at that sim instant (clock stepped, nodes given time to
    run their timers, then the command is published).  Each command must come out stamped with the clock value at which it was published."""
    h.run(h.t + 0.5, v=0.3)
    sent = []                                              # (clock at publish, v)
    for i in range(40):
        h.set_clock(h.t + 0.01)
        h.estimate()
        h.spin(0.05)                                       # a timer due at this instant runs now, before the command exists
        if i % 2 == 1:                                     # commands at 50 Hz sim time
            v = 0.300 + 0.001 * (i // 2 + 1)
            n0 = len(h.out)
            h.command(v)
            sent.append((h.t, v))
            h.spin(0.05)
    h.spin(0.3)
    lat = []
    for t, v in sent:
        m = [o for o in h.out if abs(o.twist.linear.x - v) < 1e-9]
        assert m, f'command {v} never forwarded'
        lat.append(m[0].header.stamp.sec + m[0].header.stamp.nanosec * 1e-9 - t)
    assert max(lat) < 1e-3, f'added latency {[round(1e3 * x, 1) for x in lat]} ms'


def test_watchdog_hold_then_estop_without_commands(h):      # last: it ends in estop (latched)
    h.run(h.t + 0.5, v=0.3)
    n0, e0 = len(h.out), len(h.events)
    h.run(h.t + 0.15)                                      # estimates only, no commands: still inside the 0.2 s watchdog
    assert len(h.out) - n0 >= 5, 'timer does not keep publishing while commands are missing'
    assert not [e for e in h.events[e0:] if e.startswith('hold')]
    h.run(h.t + 0.2)                                       # beyond 0.2 s without a command
    assert 'hold,watchdog' in h.events[e0:], h.events[e0:]
    assert h.status[-1] == 'hold'
    h.run(h.t + 0.8)                                       # beyond hold_time 0.5 s
    assert 'estop,hold_timeout_watchdog' in h.events[e0:], h.events[e0:]
