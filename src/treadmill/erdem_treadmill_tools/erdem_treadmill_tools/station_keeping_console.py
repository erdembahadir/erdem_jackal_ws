"""Terminal console for station keeping (operator tool).

e engage, d disengage, r capture the lidar reference and reset the estimator (belt stopped, robot at rest at x0),
x reset the supervisor's estop, q quit (the controller keeps its mode).
Simulator only (refused otherwise): disturbances like the experiment runner's pushes, applied to Gazebo:
i / k push +x / -x, j / l push +y / -y, u / o yaw kick + / -.
The status line shows mode, pose error, belt speed estimate, why the estimate is invalid, the supervisor state and
the last refusal.  Every service reply (success or refusal) and every local refusal is also printed in full as its
own line above the status line.  Reads /treadmill/state (FTMS logger, operator side) only to refuse the capture while the
belt runs (warning only: FTMS reports the console setpoint) and the estop reset while a fault phase is in progress on a running
belt.
Any supervisor fault (fault_* / estop) shows "!!! PULL THE SAFETY KEY !!!" in red at the start of the status line, rings
the terminal bell once per second and prints the fault as its own line.
The robot e-stop (platform/emergency_stop) shows as ROBOT E-STOP.  A controller command without wheel motion for > 1 s shows
as COMMAND BUT NO WHEEL MOTION (yellow, printed once per occurrence): the wheels are not following for a reason the console cannot see.
"""
import atexit
import math
import os
import select
import shutil
import signal
import sys
import termios
import time
import tty

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate, TreadmillState
from erdem_treadmill_tools.console_logic import (
    alarm_text, capture_refusal, capture_warning, estop_reset_refusal, estop_text, ESTIMATE_STALE, invalid_reason, no_motion_text, NoMotionFlag,
    PUSH_TIME, PUSHES, parse_mode, push_wrench, status_line)

HELP = ('e engage  d disengage  r reference+estimator reset  x reset estop  q quit | sim only: i/k push +x/-x  '
        'j/l push +y/-y  u/o yaw kick +/-')
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Console(Node):
    def __init__(self):
        super().__init__('station_keeping_console')
        ns = self.declare_parameter('robot_ns', 'j100_0000').value
        self.setpoint = (self.declare_parameter('setpoint_x', 0.03).value, 0.0, 0.0)
        self.est = None
        self.est_t = None
        self.state = None
        self.ref_points = None
        self.reject = ''
        self.mode = 'disengaged'
        self.mode_reason = ''
        self.sup = ''
        self.robot_speed = None
        self.message = ''
        self.message_t = 0.0
        self.log_lines = []        # every reply / refusal, printed as its own line above the status line (never truncated)
        self.pending = None        # (future, what, next_step)
        self.wrench = None         # gz publishers, created on the first push
        self.clear_at = None
        self.gz_tried = False
        self.t_start = self.now_s()
        self.peak_y = self.peak_yaw = 0.0
        self.platform_estop = None
        self.v_cmd, self.v_cmd_t = None, None
        self.no_motion = NoMotionFlag()
        self.no_motion_on = False
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self.on_est, 10)
        self.create_subscription(TreadmillState, '/treadmill/state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(PointCloud2, '/treadmill/reference_cloud',
                                 lambda m: setattr(self, 'ref_points', m.width * m.height), LATCHED)
        self.create_subscription(String, '/treadmill/lidar_rejects', lambda m: setattr(self, 'reject', m.data), 10)
        self.create_subscription(String, '/treadmill/supervisor_status', self.on_sup, 10)
        self.create_subscription(String, '/treadmill/supervisor_event', lambda m: self.say('supervisor event: ' + m.data), 50)
        self.create_subscription(String, '/treadmill/controller/status', self.on_mode, LATCHED)
        self.create_subscription(Odometry, f'/{ns}/platform/odom/filtered',
                                 lambda m: setattr(self, 'robot_speed', m.twist.twist.linear.x), 10)
        # best effort: that is how the platform publishes it
        self.create_subscription(Bool, f'/{ns}/platform/emergency_stop', self.on_platform_estop, qos_profile_sensor_data)
        self.create_subscription(ControlDebug, '/treadmill/control_debug', self.on_debug, 10)
        self.engage = self.create_client(SetBool, '/treadmill/controller/engage')
        self.capture = self.create_client(Trigger, '/lidar_localizer/capture_reference')
        self.ekf_reset = self.create_client(Trigger, '/treadmill_ekf/reset')
        self.estop_reset = self.create_client(Trigger, '/safety_supervisor/reset_estop')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text):
        self.message, self.message_t = text, self.now_s()
        self.log_lines.append(f'{time.strftime("%H:%M:%S")} {text}')

    def on_est(self, m):
        self.est, self.est_t = m, self.now_s()
        self.peak_y = max(self.peak_y, 1000 * abs(m.y))
        self.peak_yaw = max(self.peak_yaw, abs(math.degrees(math.remainder(m.yaw - self.setpoint[2], 2 * math.pi))))

    def on_mode(self, m):
        engaged, reason = parse_mode(m.data)
        self.mode = 'engaged' if engaged else 'disengaged'
        if reason != self.mode_reason:          # the status is re-published at 2 Hz: report changes only
            if reason.startswith('engage refused'):
                self.say(reason)
            elif reason == 'teleop':
                self.say('disengaged by teleop: engage again with e')
        self.mode_reason = reason

    def on_sup(self, m):
        if alarm_text(m.data) and m.data != self.sup:
            self.say(alarm_text(m.data))
        self.sup = m.data

    def on_platform_estop(self, m):
        if m.data != bool(self.platform_estop):
            self.say(estop_text(m.data, self.mode == 'engaged'))
        self.platform_estop = m.data

    def on_debug(self, m):
        self.v_cmd, self.v_cmd_t = m.v_cmd, self.now_s()

    def tick_no_motion(self):
        now = self.now_s()
        v_cmd = self.v_cmd if self.v_cmd_t is not None and now - self.v_cmd_t < ESTIMATE_STALE else None
        v_wheel = self.est.v_wheel if self.est_t is not None and now - self.est_t < ESTIMATE_STALE else None
        on = self.no_motion.update(now, v_cmd, v_wheel)
        if on and not self.no_motion_on:
            self.say(no_motion_text(v_cmd))
        self.no_motion_on = on

    def flags(self):
        return (['ROBOT E-STOP'] if self.platform_estop else []) + ([no_motion_text(self.v_cmd)] if self.no_motion_on else [])

    def alarm(self):
        return alarm_text(self.sup)

    def valid_reason(self):
        age = 1e9 if self.est_t is None else self.now_s() - self.est_t
        return invalid_reason(self.ref_points, self.est, age, self.reject)

    def call(self, client, request, what, then=None):
        if self.pending:
            self.say('busy: ' + self.pending[1])
            return
        if not client.service_is_ready():
            self.say(f'{what}: service not available (is the control stack running?)')
            return
        self.say(what + ' ...')
        self.pending = (client.call_async(request), what, then)

    def poll(self):
        if not self.pending or not self.pending[0].done():
            return
        fut, what, then = self.pending
        self.pending = None
        res = fut.result()
        text = res.message or ('ok' if res.success else 'failed')
        self.say(text if text.startswith(what) else f'{what}: {text}')
        if res.success and then:
            then()

    def on_key(self, k):
        if k == 'e':
            self.call(self.engage, SetBool.Request(data=True), 'engage')
        elif k == 'd':
            self.call(self.engage, SetBool.Request(data=False), 'disengage')
        elif k == 'x':
            why = estop_reset_refusal(self.sup, None if self.state is None else self.state.speed)
            if why:
                self.say('reset estop refused: ' + why)
                return
            self.call(self.estop_reset, Trigger.Request(), 'reset estop')
        elif k in PUSHES:
            self.push(k)
        elif k == 'r':
            why = capture_refusal(self.robot_speed, self.mode == 'engaged')
            if why:
                self.say('reference refused: ' + why)
                return
            note = capture_warning(None if self.state is None else self.state.speed)
            if note:
                self.say(note)
            self.call(self.capture, Trigger.Request(), 'capture reference',
                      then=lambda: self.call(self.ekf_reset, Trigger.Request(), 'estimator reset'))

    def is_sim(self):
        return '/treadmill/gz/belt_speed' in dict(self.get_topic_names_and_types())

    def ensure_gz(self):
        """Create the gz publishers once, a few seconds after the start (so they are discovered before the first push)."""
        if self.wrench is not None or self.gz_tried or self.now_s() - self.t_start < 3.0:
            return
        self.gz_tried = True
        if not self.is_sim():
            return
        try:
            from gz.msgs10.entity_pb2 import Entity
            from gz.msgs10.entity_wrench_pb2 import EntityWrench
            from gz.transport13 import Node as GzNode
        except ImportError:
            return
        self.gz = GzNode()
        self.Entity, self.EntityWrench = Entity, EntityWrench
        self.wrench = self.gz.advertise('/world/lab_treadmill/wrench/persistent', EntityWrench)
        self.clear = self.gz.advertise('/world/lab_treadmill/wrench/clear', Entity)

    def push(self, key):
        """Disturbance on the Gazebo robot (same persistent wrench as the experiment runner, 0.1 s)."""
        if self.wrench is None:
            self.say('push refused: not running against the simulator' if self.gz_tried else 'push: starting, try again')
            return
        if self.clear_at is not None:
            return
        text, fx, fy, tz = push_wrench(key)
        w = self.EntityWrench()
        w.entity.name = 'j100_0000/robot::base_link'
        w.entity.type = self.Entity.LINK
        w.wrench.force.x, w.wrench.force.y, w.wrench.torque.z = fx, fy, tz
        self.wrench.publish(w)
        self.clear_at = self.now_s() + PUSH_TIME
        self.peak_y = self.peak_yaw = 0.0
        self.say('applied ' + text)

    def tick_push(self):
        self.ensure_gz()
        if self.clear_at is not None and self.now_s() >= self.clear_at:
            e = self.Entity()
            e.name = 'j100_0000/robot::base_link'
            e.type = self.Entity.LINK
            self.clear.publish(e)
            self.clear_at = None

    def line(self):
        if self.message and self.now_s() - self.message_t > 15.0 and not self.pending:
            self.message = ''
        return status_line(self.mode, self.est, self.valid_reason(), self.setpoint, self.sup, self.message,
                           shutil.get_terminal_size().columns, (self.peak_y, self.peak_yaw), self.flags())


def main():
    if not sys.stdin.isatty():
        sys.exit('station_keeping_console needs a terminal on stdin')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)

    def restore():
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    atexit.register(restore)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    rclpy.init()
    node = Console()
    tty.setcbreak(fd)
    print(HELP + '\r')
    last_bell = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.poll()
            node.tick_push()
            node.tick_no_motion()
            if select.select([fd], [], [], 0)[0]:
                keys = os.read(fd, 32).decode(errors='ignore')
                if 'q' in keys:
                    break
                for k in keys:
                    node.on_key(k)
            for text in node.log_lines:
                sys.stdout.write('\r\x1b[K' + text + '\r\n')
            node.log_lines.clear()
            line = node.line()
            if node.alarm():
                line = '\x1b[1;37;41m' + line + '\x1b[0m'
                if time.monotonic() - last_bell > 1.0:
                    line, last_bell = '\a' + line, time.monotonic()
            elif node.no_motion_on:
                line = '\x1b[1;30;43m' + line + '\x1b[0m'
            sys.stdout.write('\r\x1b[K' + line)
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        restore()
        sys.stdout.write('\n')
        try:
            node.destroy_node()
        except Exception:             # context already shut down by the SIGINT handler
            pass
        rclpy.try_shutdown()          # idempotent: no second rcl_shutdown on an already shut-down context


if __name__ == '__main__':
    main()
