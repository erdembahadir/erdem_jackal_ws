#!/usr/bin/env python3
"""Runaway test in Gazebo: a faulty controller output on a running belt. Does the safety supervisor keep the robot's footprint
off the motor hood (forward runaway) and on the belt (backward runaway)?

Per direction, one fresh sim:
1. Start the headless sim (estimator, reference at x0) and the controller and supervisor as separate processes, with the
   robot's configuration and a parameter profile (control.yaml + control_robot.yaml + profiles/<profile>.yaml, plus what
   control_robot.launch.py adds; the estop request is pointed away so the belt keeps running like the real one).
2. Engage, start the belt at --kmh (sim ramp), station keeping for --settle s.
3. Kill controller_node and publish a constant /treadmill/cmd_vel_raw at 50 Hz: v = +v_max (forward) or v = v_min
   (backward), w = 0. This is the faulty controller output; the supervisor still sees a live command stream.
4. Record the ground-truth pose (/treadmill/oracle_estimate) and the supervisor status for --inject s.

Result: the minimum footprint margin to the hood (forward) or to the rear belt end (backward), from the true pose and the
supervisor's geometry; < 0 means the footprint reached the hood or left the belt. The sim's own collision with the hood
model stops the robot at contact, so a margin near 0 means it hit the hood.

  sim_mode && python3 analysis/comparison_gz/runaway_gz.py --profile tuned --direction forward backward [--kmh 1.0]
Runs in the sim domain only (ROS_DOMAIN_ID 42, localhost, no zenoh).
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool

from erdem_treadmill_msgs.msg import TreadmillEstimate
from run_protocol_gz import NS, Probe, start, stop

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('runaway_gz.py')   # never against the robot: sim_mode environment only

HERE = os.path.dirname(os.path.abspath(__file__))


def config_files(profile):
    share = get_package_share_directory('erdem_treadmill_control')
    return [os.path.join(share, 'config', 'control.yaml'), os.path.join(share, 'config', 'control_robot.yaml'),
            os.path.join(share, 'config', 'profiles', f'{profile}.yaml')]


def supervisor_params(files):
    p = {}
    for f in files:
        y = (yaml.safe_load(open(f)) or {}).get('safety_supervisor', {}).get('ros__parameters', {}) or {}
        for k, v in y.items():
            if isinstance(v, dict):
                p.setdefault(k, {}).update(v)
            else:
                p[k] = v
    return p


def margins(x, y, yaw, g):
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    hl, hw = 0.5 * g['robot_length'], 0.5 * g['robot_width']
    ex, ey = hl * c + hw * s, hl * s + hw * c
    return g['front_obstacle_x'] - (x + ex), (x - ex) - g['rear_edge_x'], g['side_edge_y'] - (abs(y) + ey)


class Watch(Probe):
    def __init__(self):
        super().__init__()
        self.truth, self.status = [], []
        self.n.create_subscription(TreadmillEstimate, '/treadmill/oracle_estimate',
                                   lambda m: self.truth.append((time.time(), m.x, m.y, m.yaw)), 50)
        self.n.create_subscription(String, '/treadmill/supervisor_status', lambda m: self.status.append((time.time(), m.data)), 50)
        self.events = []
        self.estlog = []
        self.n.create_subscription(TreadmillEstimate, '/treadmill/estimate',
                                   lambda m: self.estlog.append((time.time(), m.x, m.y, m.yaw)), 50)
        self.n.create_subscription(String, '/treadmill/supervisor_event', lambda m: self.events.append((time.time(), m.data)), 50)
        self.belt = self.n.create_publisher(Float64, '/treadmill/cmd_speed', 10)
        self.raw = self.n.create_publisher(TwistStamped, '/treadmill/cmd_vel_raw', 10)


def one(a, direction, out):
    tag = f'{time.strftime("%Y%m%d_%H%M%S")}_runaway_{direction}_{a.profile}_{a.kmh:.1f}kmh'
    d = os.path.join(out, tag)
    os.makedirs(d)
    subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    files = config_files(a.profile)
    sp = supervisor_params(files)
    geom = sp['geometry']
    v_bad = {'forward': sp['limits']['v_max'], 'backward': sp['limits']['v_min'], 'zero': 0.0, 'lateral': None,
             'lateral_neg': None}[direction]
    w_bad = {'lateral': sp['limits']['w_max'], 'lateral_neg': -sp['limits']['w_max']}.get(direction, 0.0)
    res = {'run': tag, 'direction': direction, 'profile': a.profile, 'kmh': a.kmh, 'v_injected': v_bad, 'w_injected': w_bad,
           'a_max': sp['limits']['a_max']}
    procs = {}
    teleop = f'[/{NS}/joy_teleop/cmd_vel,/{NS}/twist_marker_server/cmd_vel,/{NS}/rc_teleop/cmd_vel]'
    pf = sum((['--params-file', f] for f in files), [])
    try:
        procs['sim'] = start(['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false',
                              'estimator:=true', 'x:=0.03'], os.path.join(d, 'sim.log'))
        w = Watch()
        end = time.time() + 180
        while time.time() < end and not (w.est and w.est.valid):
            w.spin(0.5)
        if not (w.est and w.est.valid):
            raise RuntimeError('estimate never valid')
        common = ['-p', 'use_sim_time:=true', '-p', f'teleop_topics:={teleop}', '-p', f'platform_estop_topic:=/{NS}/platform/emergency_stop']
        procs['ctl'] = start(['ros2', 'run', 'erdem_treadmill_control', 'controller_node', '--ros-args', '-r', '__node:=controller_node']
                             + pf + common + ['-p', 'controller:=pid', '-p', 'engage_on_start:=false'], os.path.join(d, 'controller.log'))
        procs['sup'] = start(['ros2', 'run', 'erdem_treadmill_control', 'safety_supervisor', '--ros-args', '-r',
                              '__node:=safety_supervisor', '-r', '/treadmill/estop_request:=/sim_validation/estop_request']
                             + pf + common + ['-p', f'robot_ns:={NS}', '-p', f'imu_topic:=/{NS}/sensors/imu_0/data'],
                             os.path.join(d, 'supervisor.log'))
        procs['oracle'] = start(['ros2', 'run', 'erdem_treadmill_sim', 'oracle_estimate', '--ros-args', '-p', 'use_sim_time:=true'],
                                os.path.join(d, 'oracle.log'))
        w.spin(6.0)
        r = w.call(w.engage, SetBool.Request(data=True))
        if not r.success:
            raise RuntimeError(f'engage: {r.message}')
        w.spin(3.0)
        for _ in range(5):
            w.belt.publish(Float64(data=a.kmh / 3.6))
            w.spin(0.2)
        w.spin(a.settle)
        if not w.truth:
            raise RuntimeError('no ground truth (oracle_estimate)')
        res['x_before'] = round(w.truth[-1][1], 4)
        res['status_before'] = w.status[-1][1] if w.status else ''
        stop(procs.pop('ctl'))                                     # the controller dies ...
        t_inj = time.time()
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        if v_bad is None:                                            # lateral: v at the belt-speed estimate, w at w_max
            v_bad = float(w.est.belt_speed) if w.est else a.kmh / 3.6
            res['v_injected'] = round(v_bad, 4)
        msg.twist.linear.x = float(v_bad)                            # ... and a faulty one commands v_max / v_min / 0
        msg.twist.angular.z = float(w_bad)
        while time.time() - t_inj < a.inject:
            msg.header.stamp = w.n.get_clock().now().to_msg()
            w.raw.publish(msg)
            w.spin(0.02)
        tr = [(t - t_inj, x, y, yaw) for t, x, y, yaw in w.truth if t >= t_inj - 0.5]
        m = [(t, *margins(x, y, yaw, geom)) for t, x, y, yaw in tr]
        res['min_front_m'] = round(min(q[1] for q in m), 4)
        res['min_rear_m'] = round(min(q[2] for q in m), 4)
        res['min_side_m'] = round(min(q[3] for q in m), 4)
        res['min_margin_m'] = min(res['min_front_m'], res['min_rear_m'])
        res['pass_2cm'] = res['min_margin_m'] >= 0.02
        res['x_range'] = [round(min(q[1] for q in tr), 4), round(max(q[1] for q in tr), 4)]
        res['max_abs_y'] = round(max(abs(q[2]) for q in tr), 4)
        res['max_abs_yaw_deg'] = round(math.degrees(max(abs(q[3]) for q in tr)), 2)
        res['barrier_events'] = [e for t, e in w.events if t >= t_inj and e.startswith('barrier')]
        res['statuses_after'] = sorted({s for t, s in w.status if t >= t_inj})
        res['first_fault_s'] = next((round(t - t_inj, 2) for t, s in w.status if t >= t_inj and s.startswith('fault')), None)
        with open(os.path.join(d, 'estimate.csv'), 'w') as f:
            f.write('t_s,x,y,yaw\n')
            for t, x, y, yaw in w.estlog:
                if t >= t_inj - 0.5:
                    f.write(f'{t - t_inj:.3f},{x:.4f},{y:.4f},{yaw:.4f}\n')
        with open(os.path.join(d, 'truth.csv'), 'w') as f:
            f.write('t_s,x,y,yaw,margin_front,margin_rear,margin_side\n')
            for (t, x, y, yaw), (_, mf, mr, ms) in zip(tr, m):
                f.write(f'{t:.3f},{x:.4f},{y:.4f},{yaw:.4f},{mf:.4f},{mr:.4f},{ms:.4f}\n')
        w.n.destroy_node()
    except Exception as e:                                         # noqa: BLE001
        res['error'] = str(e)
    finally:
        for k in ('ctl', 'sup', 'oracle', 'sim'):
            stop(procs.get(k))
        subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    print(json.dumps(res), flush=True)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--profile', default='tuned')
    ap.add_argument('--direction', nargs='+', default=['forward', 'backward', 'zero', 'lateral'],
                    choices=['forward', 'backward', 'zero', 'lateral', 'lateral_neg'],
                    help='faulty controller output: forward +v_max, backward v_min (-0.2), zero (wheels stopped, the joystick-'
                         'release case), lateral / lateral_neg (v = belt-speed estimate, w = +w_max / -w_max)')
    ap.add_argument('--kmh', type=float, default=1.0)
    ap.add_argument('--settle', type=float, default=15.0, help='[s wall] station keeping before the fault')
    ap.add_argument('--inject', type=float, default=6.0, help='[s wall] faulty command duration')
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/runaway_gz'))
    a = ap.parse_args()
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp' or os.environ.get('ROS_DOMAIN_ID') != '42':
        sys.exit('run in sim_mode (ROS_DOMAIN_ID 42, no zenoh): never against the robot')
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    R = [one(a, dr, a.out) for dr in a.direction]
    rclpy.shutdown()
    with open(os.path.join(a.out, f'runaway_{time.strftime("%Y%m%d_%H%M%S")}.json'), 'w') as f:
        json.dump(R, f, indent=1)
    return 0 if all('error' not in r for r in R) else 1


if __name__ == '__main__':
    sys.exit(main())
