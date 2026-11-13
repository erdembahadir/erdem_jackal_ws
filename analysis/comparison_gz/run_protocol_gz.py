#!/usr/bin/env python3
"""Controller comparison protocol in Gazebo (treadmill_matlab docs/comparison_protocol.md), one fresh sim per run.

Per run: headless sim with the estimator (sim config, reference auto-captured at x0) -> control_robot.launch.py on the sim
robot (robot limits and gains, as in the P0 validation; the estop request is pointed away so the belt behaves like the real
one) -> oracle_estimate (ground truth, test only) -> ~/set_controller <ctrl> while disengaged -> bag (run_recorder's topic list
+ /treadmill/oracle_estimate, sim time) -> protocol_steps --sim-belt (step timer, belt start / STOP) -> engage -> wait for
protocol_steps -> teardown -> protocol_metrics on the bag.  The operator's role is played by this script: engage only.

  sim_mode && python3 analysis/comparison_gz/run_protocol_gz.py --ctrl pid smc adrc --kmh 1.0 --repeats 3 [--out DIR] [--belt-ramp 0.5]
Runs in the sim domain only (ROS_DOMAIN_ID 42, localhost, no zenoh).
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from erdem_treadmill_msgs.msg import TreadmillEstimate
from erdem_treadmill_msgs.srv import SetController
from erdem_treadmill_tools.run_recorder import topics

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('run_protocol_gz.py')   # never against the robot: sim_mode environment only

NS = 'j100_0000'
PLATFORM_OUT = f'/{NS}/platform_velocity_controller/cmd_vel_out'   # diff_drive_controller limited output (publish_limited_velocity)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def start(cmd, log):
    return subprocess.Popen(cmd, stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(p, sig=signal.SIGINT, timeout=20):
    if p and p.poll() is None:
        os.killpg(p.pid, sig)
        try:
            p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait(timeout=5)


class Probe:
    def __init__(self):
        self.n = rclpy.create_node('protocol_gz_runner', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.est, self.mode, self.sup = None, '', ''
        self.n.create_subscription(TreadmillEstimate, '/treadmill/estimate', lambda m: setattr(self, 'est', m), 10)
        self.n.create_subscription(String, '/treadmill/controller/status', lambda m: setattr(self, 'mode', m.data), LATCHED)
        self.n.create_subscription(String, '/treadmill/supervisor_status', lambda m: setattr(self, 'sup', m.data), 10)
        # robot e-stop released (control_robot.launch.py gates engage on it, as on the robot); best effort like the platform
        self.estop = self.n.create_publisher(Bool, f'/{NS}/platform/emergency_stop', qos_profile_sensor_data)
        self.engage = self.n.create_client(SetBool, '/treadmill/controller/engage')
        self.setc = self.n.create_client(SetController, '/controller_node/set_controller')
        self.t_estop = 0.0

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            if time.time() - self.t_estop >= 0.5:
                self.estop.publish(Bool(data=False))
                self.t_estop = time.time()
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def call(self, cli, req, timeout=15.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{cli.srv_name} not available')
        f = cli.call_async(req)
        end = time.time() + timeout
        while not f.done() and time.time() < end:
            self.spin(0.05)
        if not f.done():
            raise RuntimeError(f'{cli.srv_name}: no reply')
        return f.result()


def one_run(a, ctrl, kmh, rep, out):
    tag = f'{time.strftime("%Y%m%d_%H%M%S")}_gz_{ctrl}{"base" if a.profile == "baseline" else ""}{f"_d{a.delay_ms:g}" if a.delay_ms else ""}_{kmh:.1f}kmh_r{rep}'
    d = os.path.join(out, tag)
    os.makedirs(d)
    subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    procs = {}
    res = {'run': tag, 'ctrl': ctrl, 'kmh': kmh, 'repeat': rep, 'belt_ramp': a.belt_ramp or 'treadmill.yaml', 'profile': a.profile}
    t_wall = time.time()
    try:
        procs['sim'] = start(['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false',
                              'estimator:=true', 'x:=0.03'] + ([f'belt_ramp:={a.belt_ramp}'] if a.belt_ramp else []),
                             os.path.join(d, 'sim.log'))
        pr = Probe()
        end = time.time() + 180
        while time.time() < end and not (pr.est and pr.est.valid):
            pr.spin(0.5)
        if not (pr.est and pr.est.valid):
            raise RuntimeError('estimate never valid (sim / reference capture)')
        procs['ctl'] = start(['ros2', 'launch', 'erdem_treadmill_control', 'control_robot.launch.py', f'robot_ns:={NS}',
                              'use_sim_time:=true', 'estop_request_topic:=/sim_validation/estop_request', f'profile:={a.profile}'],
                             os.path.join(d, 'control.log'))
        procs['oracle'] = start(['ros2', 'run', 'erdem_treadmill_sim', 'oracle_estimate', '--ros-args', '-p', 'use_sim_time:=true'],
                                os.path.join(d, 'oracle.log'))
        pr.spin(6.0)
        r = pr.call(pr.setc, SetController.Request(name=ctrl))
        if not r.success:
            raise RuntimeError(f'set_controller {ctrl}: {r.message}')
        if a.delay_ms:                       # delay injection (controller_node estimate_delay_ms), set before engage
            rr = subprocess.run(['ros2', 'param', 'set', '/controller_node', 'estimate_delay_ms', str(float(a.delay_ms))],
                                capture_output=True, text=True)
            res['delay_ms'] = a.delay_ms; res['delay_set'] = rr.stdout.strip()
            if 'successful' not in rr.stdout:
                raise RuntimeError(f'estimate_delay_ms not set: {rr.stdout} {rr.stderr}')
        bag = os.path.join(d, 'bag')
        procs['bag'] = start(['ros2', 'bag', 'record', '-s', 'mcap', '--use-sim-time', '-o', bag] + topics(NS)
                             + ['/treadmill/oracle_estimate', PLATFORM_OUT], os.path.join(d, 'bag.log'))
        pr.spin(3.0)
        procs['steps'] = start(['ros2', 'run', 'erdem_treadmill_tools', 'protocol_steps', '--controller', ctrl, '--belt-kmh',
                                f'{kmh}', '--repeat', str(rep), '--sim-belt', '--log-dir', d], os.path.join(d, 'steps.log'))
        pr.spin(4.0)
        r = pr.call(pr.engage, SetBool.Request(data=True))
        if not r.success:
            raise RuntimeError(f'engage: {r.message}')
        end = time.time() + a.timeout
        while time.time() < end and procs['steps'].poll() is None:
            pr.spin(1.0)
        rc = procs['steps'].poll()
        res['steps_exit'] = rc
        if rc is None:
            raise RuntimeError('protocol_steps did not finish in time')
        pr.call(pr.engage, SetBool.Request(data=False))
        pr.spin(1.0)
        res['supervisor_end'] = pr.sup
        pr.n.destroy_node()
    except Exception as e:                                   # noqa: BLE001
        res['error'] = str(e)
    finally:
        stop(procs.get('steps'))
        stop(procs.get('bag'))
        for k in ('oracle', 'ctl', 'sim'):
            stop(procs.get(k))
        subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    res['wall_s'] = round(time.time() - t_wall, 1)
    if 'error' not in res and res.get('steps_exit') == 0:
        m = subprocess.run(['ros2', 'run', 'erdem_treadmill_tools', 'protocol_metrics', os.path.join(d, 'bag')],
                           capture_output=True, text=True)
        open(os.path.join(d, 'metrics.txt'), 'w').write(m.stdout + m.stderr)
        res['metrics_exit'] = m.returncode
    print(json.dumps(res), flush=True)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ctrl', nargs='+', default=['pid', 'smc', 'adrc'])
    ap.add_argument('--kmh', type=float, default=1.0)
    ap.add_argument('--profile', default='tuned', choices=['tuned', 'baseline'], help='control_robot.launch.py profile')
    ap.add_argument('--delay-ms', type=float, default=0.0, help='estimate delay injected in controller_node [ms] (0 = off)')
    ap.add_argument('--repeats', type=int, default=3)
    ap.add_argument('--belt-ramp', default='', help='sim belt ramp [m/s^2] (sim.launch.py belt_ramp); empty = treadmill.yaml (0.2)')
    ap.add_argument('--first-repeat', type=int, default=1, help='number of the first repeat (to repeat an aborted run)')
    ap.add_argument('--timeout', type=float, default=900.0, help='[s wall] per protocol run')
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/protocol_gz'))
    a = ap.parse_args()
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp' or os.environ.get('ROS_DOMAIN_ID') != '42':
        sys.exit('run in sim_mode (ROS_DOMAIN_ID 42, no zenoh): never against the robot')
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    results = []
    # interleaved, as on the robot: pid r1, smc r1, pid r2, ...
    for rep in range(a.first_repeat, a.first_repeat + a.repeats):
        for c in a.ctrl:
            results.append(one_run(a, c, a.kmh, rep, a.out))
    rclpy.shutdown()
    with open(os.path.join(a.out, f'runs_{time.strftime("%Y%m%d_%H%M%S")}.json'), 'w') as f:
        json.dump(results, f, indent=1)
    return 0 if all('error' not in r and r.get('steps_exit') == 0 for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
