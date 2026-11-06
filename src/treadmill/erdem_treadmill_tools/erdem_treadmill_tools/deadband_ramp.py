"""Deadband ramp of the wheels (lab, 2 Nov 2026): streams a slow velocity ramp on /<ns>/cmd_vel, the lowest-priority twist_mux input, and records a bag.

  ros2 run erdem_treadmill_tools deadband_ramp --ros-args -p dry_run:=true -p max_travel:=1.2       # prints the plan, sends nothing
  ros2 run erdem_treadmill_tools deadband_ramp --ros-args -p max_travel:=1.2

Safety: hard cap 0.02 m/s (a larger peak is refused, every command is clipped).  Refused if the planned travel exceeds max_travel (default 0.2 m: the
default ramp drives ~1 m, which does not fit on the belt), if the robot e-stop is active or unknown, if anything else publishes on cmd_vel
(the control stack must not run), or with a low battery.  Stops when the measured travel (platform/odom) exceeds max_travel.
Any key or Ctrl-C aborts with zero commands; if this tool dies the twist_mux input times out after 0.5 s.  Teleop overrides it.
"""
import datetime
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

from erdem_treadmill_tools import deadband_profile as P
from erdem_treadmill_tools.bag_recorder import BagRecorder
from erdem_treadmill_tools.run_recorder import topics, watched


class Abort(Exception):
    pass


class Ramp(Node):
    def __init__(self):
        super().__init__('deadband_ramp')
        self.ns = self.declare_parameter('namespace', 'j100_0948').value.strip('/')
        self.peak = float(self.declare_parameter('peak', 0.015).value)
        self.ramp_time = float(self.declare_parameter('ramp_time', 60.0).value)
        self.hold = float(self.declare_parameter('hold', 5.0).value)
        self.rest = float(self.declare_parameter('rest', 5.0).value)
        self.rate = float(self.declare_parameter('rate', 50.0).value)
        self.max_travel = float(self.declare_parameter('max_travel', 0.2).value)
        self.dry_run = self.declare_parameter('dry_run', False).value
        self.countdown = int(self.declare_parameter('countdown', 5).value)
        self.min_battery = float(self.declare_parameter('min_battery', 0.5).value)
        self.battery_override = self.declare_parameter('battery_override', False).value
        self.record = self.declare_parameter('record', True).value
        self.label = self.declare_parameter('label', 'd1').value
        self.out_dir = os.path.expanduser(self.declare_parameter('out_dir', '~/erdem_jackal_data/bags').value)
        self.battery = self.estop = None
        self.guard = P.TravelGuard(self.max_travel)
        self.over = False
        self.pub = None
        self.create_subscription(BatteryState, f'/{self.ns}/platform/bms/state', self.on_bms, 10)
        self.create_subscription(Bool, f'/{self.ns}/platform/emergency_stop', lambda m: setattr(self, 'estop', m.data), qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/{self.ns}/platform/odom', self.on_odom, qos_profile_sensor_data)
        self.odom_seen = False

    def on_bms(self, m):
        self.battery = m.percentage if m.percentage <= 1.0 else m.percentage / 100.0

    def on_odom(self, m):
        self.odom_seen = True
        if self.guard.update(time.monotonic(), m.twist.twist.linear.x):      # local clock: a wrong stamp cannot hide or fake travel
            self.over = True

    def send(self, v):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = P.capped(v)
        self.pub.publish(m)

    def stop(self, n=25):
        for _ in range(n):
            self.send(0.0)
            time.sleep(0.02)


def refusal(node):
    """Why the ramp may not start ('' = it may)."""
    if node.estop is None:
        return f'robot e-stop state unknown (no message on /{node.ns}/platform/emergency_stop)'
    if node.estop:
        return 'robot e-stop is active: release it (the wheels would not move)'
    if not node.odom_seen:
        return f'no odometry on /{node.ns}/platform/odom: the travel guard would not work'
    others = P.other_publishers(i.node_name for i in node.get_publishers_info_by_topic(f'/{node.ns}/cmd_vel'))
    if others:
        return f'other publisher(s) on /{node.ns}/cmd_vel: {others}: stop the control stack first'
    if (node.battery is None or node.battery < node.min_battery) and not node.battery_override:
        return f'battery unknown or below {100 * node.min_battery:.0f} % (override: -p battery_override:=true)'
    return ''


def main():
    rclpy.init()
    node = Ramp()
    try:
        t, v = P.make(node.peak, node.ramp_time, node.hold, node.rest, node.rate)
    except ValueError as e:
        print(f'REFUSED: {e}')
        return 2
    travel = P.max_travel(t, v)
    print(f'ramp: peak {1e3 * node.peak:.1f} mm/s (cap {1e3 * P.HARD_CAP:.0f}), {node.ramp_time:.0f} s up, {node.hold:.0f} s hold, {node.ramp_time:.0f} s down, '
          f'{node.rest:.0f} s rest, then reversed: {t[-1]:.0f} s; travel up to {travel:.3f} m from the start and back; limit max_travel {node.max_travel:.3f} m')
    if travel > node.max_travel:
        print(f'REFUSED: planned travel {travel:.3f} m exceeds max_travel {node.max_travel:.3f} m')
        return 2
    if node.dry_run:
        print('dry run: nothing published')
        return 0
    end = time.time() + 8.0                # the e-stop topic comes at ~1 Hz, best effort
    while time.time() < end and (time.time() + 5.0 < end or node.estop is None or not node.odom_seen):
        rclpy.spin_once(node, timeout_sec=0.05)
    why = refusal(node)
    if why:
        print('REFUSED: ' + why)
        return 2
    node.pub = node.create_publisher(TwistStamped, f'/{node.ns}/cmd_vel', 10)
    fd = sys.stdin.fileno() if sys.stdin.isatty() else None
    saved = termios.tcgetattr(fd) if fd is not None else None

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    bag, status = None, 0
    pressed = lambda: fd is not None and bool(select.select([fd], [], [], 0)[0]) and bool(os.read(fd, 64))
    try:
        if fd is not None:
            tty.setcbreak(fd)
        if node.record:
            os.makedirs(node.out_dir, exist_ok=True)
            path = os.path.join(node.out_dir, f'run_{datetime.datetime.now():%Y%m%d_%H%M%S}_{node.label}')
            bag = BagRecorder(path, topics(node.ns), watch_unpublished=watched(node.ns))
            if not bag.start():
                bag = None
                print('REFUSED: the recorder did not start (nothing was sent)')
                return 2
            print(f'recording {path}')
            time.sleep(2.0)
        for i in range(node.countdown, 0, -1):
            print(f'start in {i} s  (any key aborts)')
            end = time.time() + 1.0
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
                node.send(0.0)
                if pressed():
                    raise Abort
        node.guard = P.TravelGuard(node.max_travel)
        node.over = False
        t0, k = time.monotonic(), 0
        while k < len(t):
            if pressed():
                raise Abort
            rclpy.spin_once(node, timeout_sec=0.0)
            if node.over:
                print(f'TRAVEL LIMIT: measured {node.guard.x:+.3f} m, limit {node.max_travel:.3f} m')
                raise Abort
            if node.estop:
                print('robot e-stop went active')
                raise Abort
            k = int((time.monotonic() - t0) * node.rate)
            if k >= len(t):
                break
            node.send(v[k])
            if k % int(node.rate * 5) == 0:
                print(f'{t[k]:6.1f} s  cmd {1e3 * v[k]:+6.1f} mm/s  travel {node.guard.x:+.3f} m')
            time.sleep(max(0.0, t0 + (k + 1) / node.rate - time.monotonic()))
        node.stop()
        print('ramp done')
    except (Abort, KeyboardInterrupt):
        node.stop()
        print('ABORTED: zero sent')
        status = 1
    finally:
        node.stop(10)
        if saved is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        if bag is not None:
            time.sleep(1.0)
            if bag.stop() is None:
                status = 3
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
