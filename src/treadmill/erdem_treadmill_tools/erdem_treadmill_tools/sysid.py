"""System identification of the Jackal's velocity actuators (runs on the robot; also in the simulator).

Publishes a velocity profile (see sysid_profiles) on /<ns>/cmd_vel, the lowest-priority twist_mux input, so any
teleop (joystick, keyboard, RViz marker) overrides it; records a bag of commands and measurements.

  ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps            # robot: namespace j100_0948
  ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p dry_run:=true
  ros2 run erdem_treadmill_tools sysid --ros-args -p record_only:=5.0      # recorder test: 5 s bag, NO velocity publisher
  ros2 run erdem_treadmill_tools sysid --ros-args -p profile:=linear_steps -p step_speeds:="[0.05, 0.08, 0.10, 0.20]" \
      -p extra_topics:="['sensors/lidar3d_0/points']"                   # floor timing test (analysis/timing_fix)
  ros2 run erdem_treadmill_tools sysid --ros-args -p namespace:=j100_0000 -p profile:=yaw_osc -p battery_override:=true   # sim

Safety: hard caps |v| <= 0.5 m/s, |w| <= 0.8 rad/s (parameters max_v / max_w may only lower them; a profile that
needs more is refused, never clipped); dry run prints the profile and the expected travel; countdown; any key or
Ctrl-C aborts (zero twist several times); dead-man: commands are streamed at 50 Hz, if this tool dies the twist_mux
input times out after 0.5 s and the platform brakes. Battery from the BMS at start; refused below min_battery
unless battery_override.  Bag: ~/erdem_jackal_data/bags/sysid_<profile>_<timestamp>/
"""
import datetime
import json
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from erdem_treadmill_tools import sysid_profiles as P
from erdem_treadmill_tools.bag_recorder import BagRecorder

# topics recorded (relative to the robot namespace; missing ones are simply absent from the bag)
REC_TOPICS = ['cmd_vel', 'platform/cmd_vel', 'joy_teleop/cmd_vel', 'platform/joint_states', 'sensors/imu_0/data',
              'sensors/camera_0/imu/data', 'platform/odom', 'platform/odom/filtered', 'platform/bms/state', 'tf',
              'tf_static', 'sysid/info']


class Abort(Exception):
    pass


class Sysid(Node):
    def __init__(self):
        super().__init__('sysid')
        self.ns = self.declare_parameter('namespace', 'j100_0948').value.strip('/')
        self.profile = self.declare_parameter('profile', 'linear_steps').value
        self.rate = float(self.declare_parameter('rate', 50.0).value)
        self.max_v = float(self.declare_parameter('max_v', P.HARD_MAX_V).value)
        self.max_w = float(self.declare_parameter('max_w', P.HARD_MAX_W).value)
        self.dry_run = self.declare_parameter('dry_run', False).value
        self.countdown = int(self.declare_parameter('countdown', 5).value)
        self.min_battery = float(self.declare_parameter('min_battery', 0.5).value)
        self.battery_override = self.declare_parameter('battery_override', False).value
        self.record = self.declare_parameter('record', True).value
        self.out_dir = os.path.expanduser(self.declare_parameter('out_dir', '~/erdem_jackal_data/bags').value)
        # sine sweep shape (it drives forward: travel ~ mean * duration)
        self.sweep = {'mean': float(self.declare_parameter('sweep_mean', 0.2).value),
                      'amp': float(self.declare_parameter('sweep_amp', 0.05).value),
                      'duration': float(self.declare_parameter('sweep_duration', 20.0).value)}
        # record_only > 0: only the recorder runs for that many seconds; no velocity publisher is even created
        self.record_only = float(self.declare_parameter('record_only', 0.0).value)
        # linear_steps step sizes [m/s] (default 0.1 0.2 0.3 0.5); the floor step test of the lab sheet uses
        # [0.05, 0.08, 0.10, 0.20]: peak wheel acceleration ~0.7-2 m/s^2 (steps of 0.1 already reach the platform's 2.0)
        self.step_speeds = [float(x) for x in self.declare_parameter('step_speeds', [0.1, 0.2, 0.3, 0.5]).value]
        self.step_hold = float(self.declare_parameter('step_hold', 2.0).value)
        # extra topics to record (relative to the namespace), e.g. the timing test on the floor (analysis/timing_fix):
        # extra_topics:="['sensors/lidar3d_0/points']" (raw XT32 cloud, ~30 MB/s)
        self.extra_topics = [str(x).strip('/') for x in self.declare_parameter('extra_topics', ['']).value if str(x).strip('/')]
        self.battery = None
        self.pub = None if self.record_only > 0 else self.create_publisher(TwistStamped, f'/{self.ns}/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_info = self.create_publisher(String, f'/{self.ns}/sysid/info', latched)
        self.create_subscription(BatteryState, f'/{self.ns}/platform/bms/state', self.on_bms, 10)

    def on_bms(self, m):
        pct = m.percentage if m.percentage <= 1.0 else m.percentage / 100.0      # BatteryState: 0..1 (some drivers 0..100)
        self.battery = (pct, m.voltage)

    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub.publish(m)

    def stop(self, n=10):
        for _ in range(n):
            self.send(0.0, 0.0)
            time.sleep(0.02)


def key_pressed(fd):
    return fd is not None and bool(select.select([fd], [], [], 0)[0]) and bool(os.read(fd, 64))


def record_only(node, log):
    """Recorder test without motion: record REC_TOPICS for node.record_only seconds, nothing is published."""
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(node.out_dir, f'sysid_recordonly_{stamp}')
    os.makedirs(node.out_dir, exist_ok=True)
    bag = BagRecorder(path, [f'/{node.ns}/{x}' for x in REC_TOPICS + node.extra_topics], log)
    try:
        if not bag.start():
            log('recorder did not start')
            return 2
        log(f'record only: {path}, {node.record_only:.0f} s, no velocity publisher')
        end = time.time() + node.record_only
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        ok = bag.stop() is not None
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 3


def main():
    rclpy.init()
    node = Sysid()
    log = print
    try:
        kw = node.sweep if node.profile == 'sine_sweep' else \
            ({'speeds': tuple(node.step_speeds), 'hold': node.step_hold} if node.profile == 'linear_steps' else {})
        t, v, w = P.make(node.profile, rate=node.rate, **kw)
    except ValueError as e:
        log(f'REFUSED: {e}')
        return 2
    why = P.check_limits(v, w, node.max_v, node.max_w)
    log(P.describe(node.profile, t, v, w))
    if why:
        log('REFUSED: ' + why)
        return 2
    log(f'command topic /{node.ns}/cmd_vel (twist_mux priority 1: teleop overrides), {node.rate:.0f} Hz')
    end = time.time() + 5.0
    while node.battery is None and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.battery is None:
        log(f'battery: no message on /{node.ns}/platform/bms/state within 5 s')
    else:
        log(f'battery: {100 * node.battery[0]:.0f} % ({node.battery[1]:.2f} V)')
    if node.dry_run:
        log('dry run: nothing published')
        return 0
    if node.record_only > 0:
        return record_only(node, log)
    low = node.battery is None or node.battery[0] < node.min_battery
    if low and not node.battery_override:
        log(f'REFUSED: battery unknown or below {100 * node.min_battery:.0f} % (override: -p battery_override:=true)')
        return 2

    fd = sys.stdin.fileno() if sys.stdin.isatty() else None
    saved = termios.tcgetattr(fd) if fd is not None else None
    if fd is None:
        log('stdin is not a terminal: abort with Ctrl-C / SIGTERM only')
    bag = None
    info = {'profile': node.profile, 'rate': node.rate, 'sweep': node.sweep if node.profile == 'sine_sweep' else None, 'max_v': node.max_v, 'max_w': node.max_w,
            'battery': None if node.battery is None else node.battery[0], 'start': datetime.datetime.now().isoformat()}

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    status = 0
    try:
        if fd is not None:
            tty.setcbreak(fd)
        if node.record:
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(node.out_dir, f'sysid_{node.profile}_{stamp}')
            os.makedirs(node.out_dir, exist_ok=True)
            bag = BagRecorder(path, [f'/{node.ns}/{x}' for x in REC_TOPICS + node.extra_topics], log)
            if not bag.start():
                bag = None
                log('REFUSED: the recorder did not start (nothing was sent)')
                return 2
            info['bag'] = path
            log(f'recording {path}')
            time.sleep(2.0)                       # recorder subscribes before the first command
        node.pub_info.publish(String(data=json.dumps(info)))
        for i in range(node.countdown, 0, -1):
            log(f'start in {i} s  (any key aborts)')
            end = time.time() + 1.0
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
                node.send(0.0, 0.0)
                if key_pressed(fd):
                    raise Abort
        t0 = time.monotonic()
        k = 0
        while k < len(t):
            if key_pressed(fd):
                raise Abort
            k = int((time.monotonic() - t0) * node.rate)
            if k >= len(t):
                break
            node.send(v[k], w[k])
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(max(0.0, t0 + (k + 1) / node.rate - time.monotonic()))
        node.stop()
        log('profile done')
    except (Abort, KeyboardInterrupt):
        node.stop(25)
        log('ABORTED: zero twist sent')
        status = 1
    finally:
        node.stop()
        if saved is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        if bag is not None:
            time.sleep(1.0)                       # the stop and the platform's response go into the bag
            if bag.stop() is None:
                status = 3
            log(f'bag: {info["bag"]}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
