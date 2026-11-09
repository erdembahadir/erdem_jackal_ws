"""Stage 3 evaluation: closed-loop station keeping (FF_ONLY and PID), headless, against Gazebo ground truth.

Start the sim:  sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py gui:=false rviz:=false \
                      estimator:=true control:=true auto_capture:=false
Run:            ros2 run erdem_treadmill_sim eval_stage3 [--out DIR] [--repeats 3] [--only name ...]
Then:           python3 analysis/stage3_report.py

No ground-truth trims: the controller + supervisor drive /j100_0000/cmd_vel. Per scenario every controller runs on
(a) our estimate and (b) an oracle (Gazebo pose + true belt speed, test-only) to separate estimation error from
control error. The lidar reference is taught once per incline, belt stopped and robot at rest. A run starts with the
belt stopped and the loop closed; the belt is then commanded as the scenario says. Runs are resumable (finished runs
are skipped).
"""
import argparse
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import Parameter as PMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from erdem_treadmill_msgs.msg import ControlDebug, TreadmillEstimate
from erdem_treadmill_msgs.srv import SetController
from erdem_treadmill_sim.ground_truth import GroundTruth, WORLD
from erdem_treadmill_sim.verify import Harness, NS, ROBOT, set_pose

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('eval_stage3.py')   # never against the robot: sim_mode environment only

DURATION = 24.0
T_BELT = 1.0                   # [s] belt command time after the loop is closed
T_EVENT = 8.0                  # [s] step / stop / push time
PUSH_FORCE, PUSH_TIME = 120.0, 0.1
BELT_Y_LIMIT, BELT_X_LIMIT = 0.045, 0.44      # robot would leave the belt (margin per side / free travel)

# name, belt0, belt_after_event, incline, kind
SCENARIOS = []
for inc in (0.0, 6.0):
    for v in (0.3, 0.5, 0.8):
        SCENARIOS.append((f'steady_belt{v}_inc{int(inc)}', v, v, inc, 'steady'))
SCENARIOS += [
    ('step_0.3_to_0.8', 0.3, 0.8, 0.0, 'step'),
    ('step_0.8_to_0.3', 0.8, 0.3, 0.0, 'step'),
    ('stop_0.8_to_0', 0.8, 0.0, 0.0, 'step'),
    ('push_lateral_belt0.5', 0.5, 0.5, 0.0, 'push_y'),
    ('push_longitudinal_belt0.5', 0.5, 0.5, 0.0, 'push_x'),
]


class Runner3(Harness):
    x0 = 0.0          # [m] setpoint / taught pose in the treadmill frame (control.yaml setpoint.x); the robot is placed here before the reference is captured

    def __init__(self):
        self.recording = False
        self.rec = {'cmd': [], 'dbg': [], 'estop': [], 'est': [], 'event': []}
        super().__init__([ROBOT])
        self.gt = GroundTruth([ROBOT], keep=60000)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TwistStamped, f'/{NS}/cmd_vel', self._on_cmd, 50)
        self.create_subscription(ControlDebug, '/treadmill/control_debug', self._on_dbg, 50)
        self.create_subscription(Bool, '/treadmill/estop_request', self._on_estop, qos)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self._on_est, 50)
        self.create_subscription(String, '/treadmill/supervisor_event', self._on_event, 50)
        self.est_msg = None
        self.set_ctrl = self.create_client(SetController, '/controller_node/set_controller')
        self.ctrl_reset = self.create_client(Trigger, '/controller_node/reset')
        self.sup_reset = self.create_client(Trigger, '/safety_supervisor/reset_estop')
        self.ekf_reset = self.create_client(Trigger, '/treadmill_ekf/reset')
        self.capture = self.create_client(Trigger, '/lidar_localizer/capture_reference')
        self.params = {n: self.create_client(SetParameters, f'/{n}/set_parameters')
                       for n in ('controller_node', 'safety_supervisor')}
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_wrench_pb2 import EntityWrench
        self._Entity, self._EntityWrench = Entity, EntityWrench
        self.wrench_pub = self.gt.gz.advertise(f'/world/{WORLD}/wrench/persistent', EntityWrench)
        self.clear_pub = self.gt.gz.advertise(f'/world/{WORLD}/wrench/clear', Entity)

    # ---- callbacks
    def _on_cmd(self, m):
        if self.recording:
            self.rec['cmd'].append((self.now(), m.twist.linear.x, m.twist.angular.z))

    def _on_dbg(self, m):
        if self.recording:
            self.rec['dbg'].append((self.now(), m.sat_v or m.sat_w, m.mode, m.v_b_hat, m.ex, m.ey, m.eyaw,
                                     m.i_x, m.p_x, m.v_cmd, float(m.valid)))

    def _on_event(self, m):
        if self.recording:
            self.rec['event'].append((self.now(), m.data))

    def _on_estop(self, m):
        if self.recording:
            self.rec['estop'].append((self.now(), bool(m.data)))

    def _on_est(self, m):
        self.est_msg = m
        if self.recording:
            self.rec['est'].append((self.now(), m.x, m.y, m.yaw, m.belt_speed, float(m.valid)))

    # ---- helpers
    def call(self, client, req=None, timeout=60.0):
        client.wait_for_service(10.0)
        fut = client.call_async(req or Trigger.Request())
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise TimeoutError('service call')
            time.sleep(0.02)
        return fut.result()

    def set_param(self, node, name, value):
        pm = PMsg(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value))
        self.call(self.params[node], SetParameters.Request(parameters=[pm]))

    def use_input(self, topic):
        for n in ('controller_node', 'safety_supervisor'):
            self.set_param(n, 'estimate_topic', topic)

    def push(self, fx, fy):
        w = self._EntityWrench()
        w.entity.name = f'{ROBOT}::base_link'
        w.entity.type = self._Entity.LINK
        w.wrench.force.x, w.wrench.force.y = fx, fy
        self.wrench_pub.publish(w)
        self.wait_sim(PUSH_TIME)
        e = self._Entity()
        e.name = f'{ROBOT}::base_link'
        e.type = self._Entity.LINK
        self.clear_pub.publish(e)

    def wait_valid_estimate(self, timeout_sim=25.0):
        t0 = self.now()
        while self.now() - t0 < timeout_sim:
            m = self.est_msg
            if m is not None and m.valid and (self.now() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)) < 0.5:
                return True
            time.sleep(0.05)
        return False

    def teach(self, incline):
        """Reference for this incline: belt stopped, robot at rest on the target pose."""
        self.call(self.sup_reset)
        self.set_speed(0.0)
        self.set_incline(incline)
        self.place(incline)
        self.wait_sim(3.0)
        print('  teach:', self.call(self.capture, timeout=130).message, flush=True)

    def place(self, incline):
        theta = math.atan(incline / 100.0)
        set_pose(ROBOT, self.x0, 0.0, 0.16 + (self.x0 + 0.7) * math.tan(theta) + 0.09, 0.0, -theta)

    # ---- one run
    def run(self, scen, ctrl, source, rep, out_dir):
        name, v0, v1, inc, kind = scen
        tag = f'{name}_{ctrl}_{source}_r{rep}'
        self.recording = False
        # setup (belt ramp-down, teleport, wait, EKF reset) runs on the oracle input: with FF_ONLY on the estimate the stale belt-speed estimate of
        # the previous run kept driving the robot forward (+56-67 mm at the start of v1 / v1.1 FF_ONLY estimate runs).  The run's own input is
        # selected only once the robot stands at x0 and the estimate is valid.
        self.use_input('/treadmill/oracle_estimate')
        self.call(self.set_ctrl, SetController.Request(name=ctrl))
        self.call(self.ctrl_reset)
        self.set_speed(0.0)
        self.place(inc)
        self.wait_sim(2.0)
        self.call(self.ekf_reset)
        if not self.wait_valid_estimate():
            raise TimeoutError('no valid estimate after EKF reset')
        t_chk = self.now()
        while abs(self.est_msg.x - self.x0) > 0.03 and self.now() - t_chk < 3.0:      # a pre-reset estimate may still be the latest message
            self.wait_sim(0.1)
        if abs(self.est_msg.x - self.x0) > 0.03:
            g = self.gt.latest(ROBOT)
            raise RuntimeError(f'estimate x = {self.est_msg.x:.3f} m (ground truth {g[1][0]:.3f} m, lidar age {self.est_msg.lidar_age:.2f} s, icp fitness '
                               f'{self.est_msg.icp_fitness:.3f}) after placing the robot at x0 = {self.x0:.3f} m: reference taught elsewhere')
        g = self.gt.latest(ROBOT)
        if abs(g[1][0] - self.x0) > 0.03:
            raise RuntimeError(f'robot at x = {g[1][0]:.3f} m after setup, x0 = {self.x0:.3f} m')
        self.use_input('/treadmill/estimate' if source == 'estimate' else '/treadmill/oracle_estimate')
        self.call(self.ctrl_reset)
        # release the supervisor only now: a reset before the teleport would re-trigger |x| > limit on the stale pose
        self.call(self.sup_reset)
        self.wait_sim(0.5)
        for k in self.rec:
            self.rec[k].clear()
        t_start = self.now()
        self.recording = True
        pushed = False
        while True:
            t = self.now() - t_start
            if t >= DURATION:
                break
            belt_cmd = 0.0 if t < T_BELT else (v1 if (kind == 'step' and t >= T_EVENT) else v0)
            self.pub_speed.publish(Float64(data=float(belt_cmd)))
            if kind in ('push_x', 'push_y') and not pushed and t >= T_EVENT:
                pushed = True
                self.push(PUSH_FORCE if kind == 'push_x' else 0.0, PUSH_FORCE if kind == 'push_y' else 0.0)
            time.sleep(0.05)
        self.recording = False
        m = self.metrics(scen, ctrl, source, rep, t_start, out_dir, tag)
        return m

    # ---- metrics
    def metrics(self, scen, ctrl, source, rep, t_start, out_dir, tag):
        name, v0, v1, inc, kind = scen
        s = self.gt.window(ROBOT, t_start, t_start + DURATION)
        t = np.array([q[0] for q in s]) - t_start
        x = np.array([q[1][0] for q in s]) - self.x0           # error to the setpoint, treadmill frame
        y = np.array([q[1][1] for q in s])
        yaw = np.array([math.atan2(2 * (q[2][0] * q[2][3] + q[2][1] * q[2][2]),
                                   1 - 2 * (q[2][2] ** 2 + q[2][3] ** 2)) for q in s])
        cmd = np.array(self.rec['cmd']) if self.rec['cmd'] else np.zeros((0, 3))
        dbg = self.rec['dbg']
        # window: after the belt has reached its first speed (steps / pushes: include the event)
        t_meas = T_BELT + v0 / 0.5 + 3.0
        w = t >= t_meas
        out = {'scenario': name, 'controller': ctrl, 'source': source, 'rep': rep, 'kind': kind,
               'belt0': v0, 'belt1': v1, 'incline': inc, 'samples': int(w.sum()), 'x0': self.x0}
        if w.sum() > 10:
            for k, a in (('x', x), ('y', y)):
                out[f'rms_{k}_mm'] = float(np.sqrt(np.mean(a[w] ** 2)) * 1e3)
                out[f'max_{k}_mm'] = float(np.max(np.abs(a[w])) * 1e3)
            out['rms_yaw_deg'] = float(np.degrees(np.sqrt(np.mean(yaw[w] ** 2))))
            out['max_yaw_deg'] = float(np.degrees(np.max(np.abs(yaw[w]))))
        # settling after the event: GT back within 10 mm in x and y for 1 s
        t_ev = T_EVENT + (0.0 if kind != 'step' else 0.0)
        out['settle_s'] = float('nan')
        if kind in ('step', 'push_x', 'push_y'):
            ok = (np.abs(x) < 0.010) & (np.abs(y) < 0.010)
            # after the disturbance has produced its peak
            win = t >= t_ev
            idx = np.where(win)[0]
            peak_i = idx[np.argmax(np.hypot(x[win], y[win]))] if len(idx) else 0
            for i in range(peak_i, len(t)):
                seg = (t >= t[i]) & (t < t[i] + 1.0)
                if seg.sum() > 10 and ok[seg].all():
                    out['settle_s'] = float(t[i] - t_ev)
                    break
            out['peak_after_event_mm'] = float(np.max(np.hypot(x[win], y[win])) * 1e3) if win.any() else float('nan')
        if len(cmd) > 20:
            ct = cmd[:, 0] - t_start
            cw = ct >= t_meas
            dt = np.diff(ct)
            dv = np.diff(cmd[:, 1]) / np.maximum(dt, 1e-3)
            dw = np.diff(cmd[:, 2]) / np.maximum(dt, 1e-3)
            sel = cw[1:] & (dt < 0.2)
            out['effort_dv_rms'] = float(np.sqrt(np.mean(dv[sel] ** 2))) if sel.any() else float('nan')
            out['effort_dw_rms'] = float(np.sqrt(np.mean(dw[sel] ** 2))) if sel.any() else float('nan')
        if dbg:
            dt_ = np.array([d[0] - t_start for d in dbg])
            sat = np.array([bool(d[1]) for d in dbg])
            sel = dt_ >= t_meas
            out['sat_frac'] = float(np.mean(sat[sel])) if sel.any() else float('nan')
            low = np.array([d[2] == 'low_speed' for d in dbg])
            out['low_speed_frac'] = float(np.mean(low[sel])) if sel.any() else float('nan')
        out['estop_events'] = int(sum(1 for e in self.rec['estop'] if e[1]))
        ev = [e[1].split(',') for e in self.rec['event']]
        out['hold_events'] = sum(1 for k, c in ev if k == 'hold')
        for cause in ('lidar_outage', 'watchdog', 'lateral_limit', 'longitudinal_limit'):
            out[f'hold_{cause}'] = sum(1 for k, c in ev if k == 'hold' and c == cause)
            out[f'estop_{cause}'] = sum(1 for k, c in ev if k == 'estop' and c in (cause, 'hold_timeout_' + cause))
        out['left_belt'] = bool(np.any(np.abs(y) > BELT_Y_LIMIT) or np.any(np.abs(x + self.x0) > BELT_X_LIMIT))
        # estimate error (the controller runs on it)
        est = np.array(self.rec['est']) if self.rec['est'] else np.zeros((0, 6))
        if len(est) > 20 and len(t) > 20:
            et = est[:, 0] - t_start
            gx = np.interp(et, t, x)
            gy = np.interp(et, t, y)
            sel = et >= t_meas
            if sel.any():
                out['est_rms_x_mm'] = float(np.sqrt(np.mean((est[sel, 1] - self.x0 - gx[sel]) ** 2)) * 1e3)
                out['est_rms_y_mm'] = float(np.sqrt(np.mean((est[sel, 2] - gy[sel]) ** 2)) * 1e3)
        out['valid_frac_est'] = float(np.mean(est[:, 5])) if len(est) else float('nan')
        # time series
        os.makedirs(os.path.join(out_dir, 'csv'), exist_ok=True)
        belt = np.zeros_like(t)
        with open(os.path.join(out_dir, 'csv', tag + '.csv'), 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t', 'x', 'y', 'yaw'])
            wr.writerows(np.column_stack([t, x, y, yaw]).tolist())
        if len(cmd):
            with open(os.path.join(out_dir, 'csv', tag + '_cmd.csv'), 'w', newline='') as f:
                wr = csv.writer(f)
                wr.writerow(['t', 'v', 'w'])
                wr.writerows(np.column_stack([cmd[:, 0] - t_start, cmd[:, 1], cmd[:, 2]]).tolist())
        if dbg:
            with open(os.path.join(out_dir, 'csv', tag + '_dbg.csv'), 'w', newline='') as f:
                wr = csv.writer(f)
                wr.writerow(['t', 'v_b_hat', 'ex', 'ey', 'eyaw', 'i_x', 'p_x', 'v_cmd', 'valid'])
                wr.writerows([[d[0] - t_start, d[3], d[4], d[5], d[6], d[7], d[8], d[9], d[10]] for d in dbg])
        with open(os.path.join(out_dir, 'csv', tag + '.json'), 'w') as f:
            json.dump(out, f)
        print('  ' + tag + ': ' + ', '.join(
            f'{k}={v:.3g}' for k, v in out.items() if isinstance(v, float)), flush=True)
        return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_ws/analysis/stage3'))
    ap.add_argument('--repeats', type=int, default=3)
    ap.add_argument('--only', nargs='*')
    ap.add_argument('--controllers', nargs='*', default=['ff_only', 'pid'])
    ap.add_argument('--sources', nargs='*', default=['estimate', 'oracle'])
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'csv'), exist_ok=True)
    rclpy.init()
    r = Runner3()
    for inc in (0.0, 6.0):
        group = [s for s in SCENARIOS if s[3] == inc and (not a.only or s[0] in a.only)]
        if not group:
            continue
        print(f'\n##### incline {inc} %', flush=True)
        todo = [(s, c, src, k) for src in a.sources for s in group for c in a.controllers
                for k in range(1, a.repeats + 1)
                if not os.path.exists(os.path.join(a.out, 'csv', f'{s[0]}_{c}_{src}_r{k}.json'))]
        if not todo:
            continue
        try:
            r.teach(inc)
        except Exception as e:
            print(f'  teach FAILED: {e}', flush=True)
            continue
        for s, c, src, k in todo:
            print(f'=== {s[0]} / {c} / {src} / rep {k}', flush=True)
            try:
                r.run(s, c, src, k, a.out)
            except Exception as e:
                print(f'  FAILED: {type(e).__name__}: {e}', flush=True)
                r.recording = False
    r.call(r.sup_reset)
    r.set_speed(0.0)
    r.set_incline(0.0)
    import sys
    sys.stdout.flush()
    os._exit(0)
