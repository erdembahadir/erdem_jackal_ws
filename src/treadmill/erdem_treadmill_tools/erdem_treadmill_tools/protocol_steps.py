#!/usr/bin/env python3
"""Setpoint steps of the controller comparison protocol (treadmill_matlab docs/comparison_protocol.md), on a timer.

Same timeline in Gazebo and on the robot (Simulink: simulink/comparison/sk_protocol.m):

  operator engages at belt 0 (station_keeping_console: e)       script waits for /treadmill/controller/status "engaged"
  belt start (robot: operator on the console; Gazebo: --sim-belt publishes /treadmill/cmd_speed)
  t0 = first /treadmill/estimate with belt_speed >= 0.05 m/s   (timer anchor)
  t0 + 30  x setpoint + 0.05 m      t0 + 50  back
  t0 + 70  y setpoint + 0.01 m      t0 + 90  back
  t0 + 110 console STOP (robot: prompt + bell; Gazebo: --sim-belt publishes 0)   t0 + 125 end

Steps go through /controller_node/set_setpoint (erdem_treadmill_msgs/SetSetpoint: absolute x, y, yaw in the treadmill frame;
since 6 Nov the node keeps the controller's state on a setpoint change: no reset). The nominal setpoint is read from the controller_node parameters
setpoint.x / .y / .yaw. Every event is published on /treadmill/protocol_event (std_msgs/String "<event>,<x>,<y>,<yaw>", in
the bag) and appended to <log_dir>/<run_id>_events.csv with the node clock (sim time in Gazebo).

Abort (setpoint restored to nominal, exit 2): controller disengaged, supervisor in estop or any fault_* phase, Ctrl-C.
A supervisor "hold" is logged, not aborted (the run is marked in the event log).

The script never reads a belt-speed source other than the estimate and never commands the robot; it only moves the setpoint.

  ros2 run erdem_treadmill_tools protocol_steps --controller pid --belt-kmh 1.0 --repeat 1 [--sim-belt] [--log-dir DIR]

Metrics of the recorded bag: ros2 run erdem_treadmill_tools protocol_metrics <bag>.
"""
import argparse
import csv
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import Float64, String
from erdem_treadmill_msgs.msg import TreadmillEstimate
from erdem_treadmill_msgs.srv import SetSetpoint

# --- protocol constants (same values as simulink/comparison/sk_protocol_constants.m)
VB_DETECT = 0.05                      # [m/s] timer anchor
STEP_X = 0.05                         # [m]
STEP_Y = 0.01                         # [m]
STEP_OFFSETS = (30.0, 50.0, 70.0, 90.0)
STOP_OFFSET = 110.0
AFTER_STOP = 15.0
SPEEDS_KMH = (1.0, 1.5, 2.0)          # 2.0 added 11 Nov (lab sheets k) / l), Erdem's decision)
ABORT_STATES = ('estop',)             # plus any 'fault_*'


class ProtocolSteps(Node):
    def __init__(self, a):
        from rclpy.parameter import Parameter
        # Gazebo: the node clock is the sim clock (event log and the step timer on sim time)
        super().__init__('protocol_steps', parameter_overrides=[Parameter('use_sim_time', value=bool(a.sim_belt))])
        self.a = a
        self.status = ''
        self.sup = ''
        self.vb = None
        self.t0 = None
        self.done = set()
        self.aborted = None
        self.sp0 = None
        os.makedirs(a.log_dir, exist_ok=True)
        self.run_id = f'{time.strftime("%Y%m%d_%H%M%S")}_{a.controller}_{a.belt_kmh:.1f}kmh_r{a.repeat}'
        self.csv_path = os.path.join(a.log_dir, self.run_id + '_events.csv')
        self.csv = open(self.csv_path, 'w', newline='')
        self.w = csv.writer(self.csv)
        self.w.writerow(['t_node', 't_wall', 'event', 'x', 'y', 'yaw', 'detail'])
        # latched with the whole run's history (about 15 events): a recorder that discovers this publisher late (new
        # process, Wi-Fi) still receives the first events (start, engaged), which define the engage time in the metrics
        self.pub_ev = self.create_publisher(
            String, '/treadmill/protocol_event',
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.pub_belt = self.create_publisher(Float64, '/treadmill/cmd_speed', 10) if a.sim_belt else None
        self.create_subscription(String, '/treadmill/controller/status', self.on_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/treadmill/supervisor_status', self.on_sup, 10)
        self.create_subscription(String, '/treadmill/supervisor_event', self.on_sup_event, 10)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self.on_est, 10)
        self.cli_sp = self.create_client(SetSetpoint, '/controller_node/set_setpoint')
        self.cli_par = self.create_client(GetParameters, '/controller_node/get_parameters')

    # ---- inputs
    def on_status(self, m):
        if m.data != self.status:
            self.log('controller_status', detail=m.data)
        self.status = m.data

    def on_sup(self, m):
        if m.data != self.sup:
            self.log('supervisor_status', detail=m.data)
        self.sup = m.data

    def on_sup_event(self, m):
        self.log('supervisor_event', detail=m.data)

    def on_est(self, m):
        self.vb = m.belt_speed if m.valid else self.vb

    # ---- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, event, sp=(float('nan'),) * 3, detail=''):
        t = self.now()
        self.w.writerow([f'{t:.3f}', f'{time.time():.3f}', event, *[f'{v:.4f}' for v in sp], detail])
        self.csv.flush()
        msg = String()
        msg.data = f'{event},{sp[0]:.4f},{sp[1]:.4f},{sp[2]:.4f}' + (f',{detail}' if detail else '')
        self.pub_ev.publish(msg)
        self.get_logger().info(f'{event} {detail}')

    def spin_until(self, cond, timeout=None):
        t_end = None if timeout is None else time.monotonic() + timeout
        while rclpy.ok() and not cond():
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.check_abort():
                return False
            if t_end is not None and time.monotonic() > t_end:
                return False
        return rclpy.ok()

    def check_abort(self):
        if self.aborted:
            return True
        if 'stop' in self.done:                   # after the console STOP the operator may disengage: not an abort
            return False
        engaged_seen = 'engaged' in self.done
        if engaged_seen and not self.status.startswith('engaged'):
            self.aborted = f'controller {self.status}'
        elif self.sup in ABORT_STATES or self.sup.startswith('fault_'):
            self.aborted = f'supervisor {self.sup}'
        return self.aborted is not None

    def call(self, cli, req, timeout=2.0, wait=10.0):
        # discovery of a node that has just started can take several seconds (Gazebo start-up, Wi-Fi to the robot)
        if not cli.wait_for_service(timeout_sec=wait):
            raise RuntimeError(f'service {cli.srv_name} not available')
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            raise RuntimeError(f'service {cli.srv_name} timed out')
        return fut.result()

    def read_setpoint(self):
        req = GetParameters.Request()
        req.names = ['setpoint.x', 'setpoint.y', 'setpoint.yaw']
        res = self.call(self.cli_par, req)
        return tuple(v.double_value for v in res.values)

    def set_sp(self, event, sp):
        req = SetSetpoint.Request()
        req.x, req.y, req.yaw = sp
        res = self.call(self.cli_sp, req)
        if not res.success:
            raise RuntimeError(f'set_setpoint refused: {res.message}')
        self.log(event, sp)

    def belt(self, v):
        if self.pub_belt is not None:
            for _ in range(3):                    # the sim's interface may miss a single message right after discovery
                self.pub_belt.publish(Float64(data=float(v)))
                rclpy.spin_once(self, timeout_sec=0.05)

    # ---- protocol
    def run(self):
        a = self.a
        self.sp0 = self.read_setpoint()
        t_sub = time.monotonic()
        while time.monotonic() - t_sub < 5.0 and self.pub_ev.get_subscription_count() == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.pub_ev.get_subscription_count() == 0:
            print('\a\nWARNING: nobody records /treadmill/protocol_event (start run_recorder first, or the run has no '
                  'protocol events in its bag)\n', flush=True)
        self.log('start', self.sp0, f'controller={a.controller} belt_kmh={a.belt_kmh} repeat={a.repeat}')
        print(f'\nnominal setpoint {self.sp0}; waiting for the controller to be ENGAGED with the belt stopped '
              '(station_keeping_console: e) ...', flush=True)
        if not self.spin_until(lambda: self.status.startswith('engaged')):
            return self.finish()
        self.done.add('engaged')
        self.log('engaged', self.sp0)
        if self.vb is not None and self.vb >= VB_DETECT:
            self.aborted = f'belt already running (v_b_hat {self.vb:.3f} m/s): engage at belt 0'
            return self.finish()
        if a.sim_belt:
            self.spin_until(lambda: False, timeout=a.engage_hold)
            self.belt(a.belt_kmh / 3.6)
            self.log('belt_start_cmd', detail=f'{a.belt_kmh / 3.6:.4f} m/s')
        else:
            print(f'\a\n>>> START THE BELT on the console: {a.belt_kmh:.1f} km/h <<<\n', flush=True)
        if not self.spin_until(lambda: self.vb is not None and self.vb >= VB_DETECT):
            return self.finish()
        self.t0 = self.now()
        self.log('t0', self.sp0, f'v_b_hat {self.vb:.3f}')
        x0, y0, yaw0 = self.sp0
        plan = [(STEP_OFFSETS[0], 'step_x_out', (x0 + STEP_X, y0, yaw0)),
                (STEP_OFFSETS[1], 'step_x_back', (x0, y0, yaw0)),
                (STEP_OFFSETS[2], 'step_y_out', (x0, y0 + STEP_Y, yaw0)),
                (STEP_OFFSETS[3], 'step_y_back', (x0, y0, yaw0))]
        for off, ev, sp in plan:
            print(f'next: {ev} at t0 + {off:.0f} s', flush=True)
            if not self.spin_until(lambda: self.now() >= self.t0 + off):
                return self.finish()
            self.set_sp(ev, sp)
        if not self.spin_until(lambda: self.now() >= self.t0 + STOP_OFFSET):
            return self.finish()
        if a.sim_belt:
            self.belt(0.0)
        else:
            print('\a\a\n>>> PRESS CONSOLE STOP NOW <<<\n', flush=True)
        self.log('stop', self.sp0)
        self.done.add('stop')
        self.spin_until(lambda: False, timeout=AFTER_STOP)
        self.log('end', self.sp0)
        print('\nprotocol done: disengage after the belt has stopped (console: d).', flush=True)
        return self.finish()

    def finish(self):
        code = 0
        if self.aborted or not rclpy.ok():
            code = 2
            reason = self.aborted or 'interrupted'
            self.log('abort', detail=reason)
            try:
                if self.sp0 is not None:
                    self.set_sp('setpoint_restored', self.sp0)
            except Exception as e:                       # noqa: BLE001
                self.get_logger().error(f'could not restore the setpoint: {e}')
            restored = 'setpoint restored to nominal' if self.sp0 is not None else 'setpoint never changed'
            print(f'\a\nABORTED: {reason}. {restored}; the run does not count.\n', flush=True)
        self.csv.close()
        print(f'event log: {self.csv_path}', flush=True)
        return code


def build_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--controller', required=True, help='active controller plugin (label for the logs): pid | smc | adrc | ...')
    p.add_argument('--belt-kmh', type=float, required=True, choices=SPEEDS_KMH)
    p.add_argument('--repeat', type=int, default=1)
    p.add_argument('--sim-belt', action='store_true', help='Gazebo: start / stop the belt on /treadmill/cmd_speed')
    p.add_argument('--engage-hold', type=float, default=5.0, help='[s] Gazebo: belt start this long after engage')
    p.add_argument('--log-dir', default=os.path.expanduser('~/erdem_jackal_data/protocol'))
    return p


def main():
    a = build_parser().parse_args()
    rclpy.init()
    n = ProtocolSteps(a)
    try:
        code = n.run()
    except KeyboardInterrupt:
        n.aborted = 'Ctrl-C'
        code = n.finish()
    except Exception as e:                               # noqa: BLE001
        n.aborted = f'error: {e}'
        code = n.finish()
    n.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
