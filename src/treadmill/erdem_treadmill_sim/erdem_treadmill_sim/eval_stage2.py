"""Stage 2 evaluation of the treadmill state estimator against Gazebo ground truth (headless).

Start the sim first:   sim_mode && ros2 launch erdem_treadmill_sim sim.launch.py gui:=false rviz:=false \
                                    estimator:=true auto_capture:=false
Then:                  ros2 run erdem_treadmill_sim eval_stage2 [--out DIR] [--only name ...] [--duration 20]

Per scenario: set the incline, teleport the robot to the target pose with the belt stopped, capture the lidar
reference, start the belt, restart the EKF, then drive for `duration` s:
    cmd_vel.x = v_belt + 0.05 sin(2 pi 0.3 t) + trim    cmd_vel.w = a w sin(w t), a = 0.02 rad, f = 0.15 Hz (lateral weave)
Optional disturbances: a lateral push (gz wrench) or a box 'person' walking around the robot.
Metrics are against the Gazebo pose of the robot model (= base_link in the treadmill frame).
"""
import argparse
import csv
import math
import os
import threading
import time

import numpy as np
import psutil
import rclpy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from erdem_treadmill_msgs.msg import LidarPose, TreadmillEstimate, TreadmillState
from erdem_treadmill_sim.ground_truth import GroundTruth, WORLD
from erdem_treadmill_sim.verify import (
    Harness, NS, ROBOT, remove_model, set_pose, spawn_box)

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('eval_stage2.py')   # never against the robot: sim_mode environment only

WEAVE_A = 0.02          # [rad] heading amplitude of the lateral weave
WEAVE_F = 0.15          # [Hz]
SPEED_A, SPEED_F = 0.05, 0.3
PERSON = 'person_box'
DRIFT_KP = 0.3          # [1/s] slow ground-truth x trim: keeps the open-loop robot on the belt (it slides back
                        # slowly on the incline); the estimator never sees it

SCENARIOS = [
    # name, belt [m/s], incline [%], extra
    ('belt0.0_inc0', 0.0, 0.0, None),
    ('belt0.3_inc0', 0.3, 0.0, None),
    ('belt0.8_inc0', 0.8, 0.0, None),
    ('belt0.0_inc6', 0.0, 6.0, None),
    ('belt0.3_inc6', 0.3, 6.0, None),
    ('belt0.8_inc6', 0.8, 6.0, None),
    ('push_belt0.3', 0.3, 0.0, 'push'),
    ('person_belt0.3', 0.3, 0.0, 'person'),
    ('incline_step_belt0.3', 0.3, 0.0, 'incline_step'),
]

# time-varying belt speed (DP analogy: varying current). The belt interface ramps at 0.5 m/s^2.
TV_SCENARIOS = [
    ('tv_step_0.3_to_0.8', 0.3, 0.0, 'tv:step_up'),
    ('tv_step_0.8_to_0.3', 0.8, 0.0, 'tv:step_down'),
    ('tv_ramp_0.3_to_0.8_10s', 0.3, 0.0, 'tv:ramp'),
    ('tv_stop_0.8_to_0', 0.8, 0.0, 'tv:stop'),
]
TV_EVENT = 5.0           # [s] of the step / stop command; the ramp runs from 3 s to 13 s


def tv_command(kind, t):
    if kind == 'step_up':
        return 0.3 if t < TV_EVENT else 0.8
    if kind == 'step_down':
        return 0.8 if t < TV_EVENT else 0.3
    if kind == 'ramp':
        return 0.3 + 0.05 * min(max(t - 3.0, 0.0), 10.0)
    return 0.8 if t < TV_EVENT else 0.0


class Runner(Harness):

    def __init__(self):
        self.recording = False                 # before the subscriptions can fire
        self.state_hist, self.state_speed = [], 0.0
        super().__init__([ROBOT])
        self.gt = GroundTruth([ROBOT], keep=40000)
        self.est, self.lid = [], []
        self.state_hist = []                    # (sim time, belt speed): evaluation ground truth only
        self.state_speed = 0.0
        self.recording = False
        self.hold = [0.0, 0.0]                 # cmd_vel linear x / angular z, streamed at 20 Hz
        self.cmd = self.create_publisher(TwistStamped, f'/{NS}/cmd_vel', 10)
        self.create_timer(0.05, self._send)
        self.create_subscription(TreadmillEstimate, '/treadmill/estimate', self._on_est, 200)
        self.create_subscription(LidarPose, '/treadmill/lidar_pose', self._on_lid, 50)
        self.create_subscription(TreadmillState, '/treadmill/state', self._on_state, 50)
        self.cap = self.create_client(Trigger, '/lidar_localizer/capture_reference')
        self.rst = self.create_client(Trigger, '/treadmill_ekf/reset')
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_wrench_pb2 import EntityWrench
        from gz.msgs10.pose_pb2 import Pose
        self._Pose, self._Boolean, self._Entity, self._EntityWrench = Pose, Boolean, Entity, EntityWrench
        self.wrench_pub = self.gt.gz.advertise(f'/world/{WORLD}/wrench/persistent', EntityWrench)
        self.clear_pub = self.gt.gz.advertise(f'/world/{WORLD}/wrench/clear', Entity)

    # ---- plumbing
    def _send(self):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = float(self.hold[0]), float(self.hold[1])
        self.cmd.publish(m)

    def _on_est(self, m):
        if self.recording:
            self.est.append((self.now(), m))

    def _on_state(self, m):
        super()._on_state(m)
        self.state_speed = m.speed
        if self.recording:
            self.state_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.speed))

    def _on_lid(self, m):
        if self.recording:
            self.lid.append((self.now(), time.time(), m))

    def call(self, client, timeout=130.0):
        fut = client.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise TimeoutError('service call')
            time.sleep(0.05)
        return fut.result()

    def fast_set_pose(self, name, x, y, z, yaw=0.0):
        p = self._Pose()
        p.name = name
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.gt.gz.request(f'/world/{WORLD}/set_pose', p, self._Pose, self._Boolean, 500)

    def push(self, force_y, duration):
        w = self._EntityWrench()
        w.entity.name = f'{ROBOT}::base_link'
        w.entity.type = self._Entity.LINK
        w.wrench.force.y = force_y
        self.wrench_pub.publish(w)
        self.wait_sim(duration)
        e = self._Entity()
        e.name = f'{ROBOT}::base_link'
        e.type = self._Entity.LINK
        self.clear_pub.publish(e)

    # ---- one scenario
    def run(self, name, belt, incline, extra, duration):
        print(f'\n=== {name}: belt {belt} m/s, incline {incline} %, {extra or "no disturbance"}', flush=True)
        self.recording = False
        self.hold[:] = [0.0, 0.0]
        remove_model(PERSON)
        cap_incline = 0.0 if extra == 'incline_step' else incline
        self.set_speed(0.0)
        self.set_incline(cap_incline)
        theta = math.atan(cap_incline / 100.0)
        z0 = 0.16 + 0.7 * math.tan(theta) + 0.09
        set_pose(ROBOT, 0.0, 0.0, z0, 0.0, -theta)
        self.wait_sim(3.0)
        # teach with the belt stopped and the robot at rest on the target pose (0, 0, 0): the scene
        # does not depend on the belt, and an open-loop robot cannot hold a position on the moving belt
        r = self.call(self.cap)
        print('  capture:', r.message, flush=True)
        self.hold[0] = belt
        self.set_speed(belt)
        self.wait_sim(2.0)
        # lateral weave start offset so that y oscillates around 0
        w_w = 2 * math.pi * WEAVE_F
        y0 = -belt * WEAVE_A / w_w
        self.hold[0] = belt
        set_pose(ROBOT, 0.0, y0, z0, 0.0, -theta)
        self.wait_sim(1.0)
        self.call(self.rst)
        self.wait_sim(1.5)
        # record
        self.est.clear()
        self.lid.clear()
        self.state_hist.clear()
        procs = [p for p in psutil.process_iter(['cmdline']) if p.info['cmdline'] and any(
            'erdem_treadmill_estimator/lib' in c and (c.endswith('lidar_localizer') or c.endswith('treadmill_ekf'))
            for c in p.info['cmdline'][:2])]
        cpu0 = [sum(p.cpu_times()[:2]) for p in procs]
        wall0 = time.time()
        t_start = self.now()
        self.recording = True
        pushed = stepped = False
        if extra == 'person':
            spawn_box(PERSON, 1.2, 0.0, -2.0)
        while True:
            t = self.now() - t_start
            if t >= duration:
                break
            g = self.gt.latest(ROBOT)
            trim = float(np.clip(-DRIFT_KP * g[1][0], -0.2, 0.2)) if g is not None else 0.0
            if extra and extra.startswith('tv:'):
                self.pub_speed.publish(Float64(data=float(tv_command(extra[3:], t))))
                base = self.state_speed          # evaluation harness drives the robot with the true belt speed
            else:
                base = belt
            self.hold[0] = base + SPEED_A * math.sin(2 * math.pi * SPEED_F * t) + trim
            self.hold[1] = WEAVE_A * w_w * math.cos(w_w * t)       # heading = A sin(w t)
            if extra == 'push' and not pushed and t > 8.0:
                pushed = True
                self.push(100.0, 0.1)
            if extra == 'incline_step' and not stepped and t > 5.0:
                stepped = True
                self.pub_incline.publish(Float64(data=incline))
            if extra == 'person':
                ang = 0.6 * t + 1.0
                self.fast_set_pose(PERSON, 1.25 * math.cos(ang), 1.25 * math.sin(ang), 0.875, ang + math.pi / 2)
            time.sleep(0.05 if extra != 'person' else 0.02)
        self.recording = False
        wall = time.time() - wall0
        cpu = [sum(p.cpu_times()[:2]) - c0 for p, c0 in zip(procs, cpu0)]
        self.hold[:] = [0.0, 0.0]
        remove_model(PERSON)
        return self.metrics(name, belt, extra, t_start, duration, cpu, wall, len(procs))

    # ---- metrics
    def gt_at(self, t):
        s = self.gt.window(ROBOT, t - 0.3, t + 0.3)
        if not s:
            return None
        ts = np.array([q[0] for q in s])
        i = int(np.searchsorted(ts, t))
        if i == 0:
            q = s[0]
        elif i >= len(s):
            q = s[-1]
        else:
            a, b = s[i - 1], s[i]
            f = (t - a[0]) / max(b[0] - a[0], 1e-9)
            pos = a[1] + f * (b[1] - a[1])
            return pos, _yaw(a[2], b[2], f)
        return q[1], _yaw(q[2], q[2], 0.0)

    def vb_truth(self, t):
        if not self.state_hist:
            return float('nan')
        ts = np.array([q[0] for q in self.state_hist])
        return self.state_hist[max(0, min(len(ts) - 1, int(np.searchsorted(ts, t)) - 1))][1]

    def metrics(self, name, belt, extra, t_start, duration, cpu, wall, n_proc):
        rows = []
        for t_recv, m in self.est:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            g = self.gt_at(t)
            if g is None or not m.valid and m.lidar_age > 1e5:
                continue
            P = np.array(m.covariance).reshape(3, 3)
            e = np.array([m.x - g[0][0], m.y - g[0][1], _wrap(m.yaw - g[1])])
            rows.append([t - t_start, m.x, m.y, m.yaw, g[0][0], g[0][1], g[1], e[0], e[1], e[2], m.belt_speed,
                         self.vb_truth(t), float(m.valid), m.lidar_age, P[0, 0], P[1, 1], P[2, 2],
                         float(e @ np.linalg.solve(P + 1e-12 * np.eye(3), e)), m.icp_fitness])
        cols = ['t', 'x', 'y', 'yaw', 'x_gt', 'y_gt', 'yaw_gt', 'ex', 'ey', 'eyaw', 'vb', 'vb_true', 'valid',
                'lidar_age', 'Pxx', 'Pyy', 'Pyawyaw', 'nees', 'icp_fitness']
        A = np.array(rows) if rows else np.zeros((0, len(cols)))
        # lidar poses: error of the raw registration and timing
        lrows = []
        for t_recv, wall_recv, m in self.lid:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            g = self.gt_at(t)
            if g is None:
                continue
            lrows.append([t - t_start, m.x - g[0][0], m.y - g[0][1], _wrap(m.yaw - g[1]), m.fitness,
                          m.inlier_ratio, m.processing_ms, m.latency_ms, t_recv - t, float(m.valid),
                          m.eigenvalues[0], m.eigenvalues[1], m.eigenvalues[2],
                          math.sqrt(m.covariance[0]), math.sqrt(m.covariance[4]), math.sqrt(m.covariance[8])])
        lcols = ['t', 'ex', 'ey', 'eyaw', 'fitness', 'inlier_ratio', 'proc_ms', 'latency_ms', 'sim_delay_s',
                 'valid', 'eig0', 'eig1', 'eig2', 'sigx', 'sigy', 'sigyaw']
        L = np.array(lrows) if lrows else np.zeros((0, len(lcols)))
        sel = A[:, 0] > 1.0 if len(A) else np.zeros(0, bool)
        a = A[sel]
        out = {'scenario': name, 'belt': belt, 'samples': len(a)}
        if len(a):
            for k, c in (('x', 7), ('y', 8), ('yaw', 9)):
                out[f'rmse_{k}'] = float(np.sqrt(np.mean(a[:, c] ** 2)))
                out[f'max_{k}'] = float(np.max(np.abs(a[:, c])))
            out['rmse_yaw_deg'] = math.degrees(out['rmse_yaw'])
            out['max_yaw_deg'] = math.degrees(out['max_yaw'])
            later = a[:, 0] > 4.0
            out['rmse_vb'] = float(np.sqrt(np.mean((a[later, 10] - a[later, 11]) ** 2))) if later.any() else float('nan')
            out['nees_mean'] = float(np.mean(a[:, 17]))
            out['nees_in95'] = float(np.mean(a[:, 17] < 7.81))
            out['valid_frac'] = float(np.mean(a[:, 12]))
        if len(L):
            out['icp_rmse_x'] = float(np.sqrt(np.mean(L[:, 1] ** 2)))
            out['icp_rmse_y'] = float(np.sqrt(np.mean(L[:, 2] ** 2)))
            out['icp_rmse_yaw_deg'] = math.degrees(float(np.sqrt(np.mean(L[:, 3] ** 2))))
            out['icp_ms_mean'] = float(np.mean(L[:, 6]))
            out['icp_ms_max'] = float(np.max(L[:, 6]))
            out['lidar_latency_wall_ms'] = float(np.mean(L[:, 7]))
            out['lidar_delay_sim_s'] = float(np.mean(L[:, 8]))
            out['icp_valid_frac'] = float(np.mean(L[:, 9]))
        if extra and extra.startswith('tv:') and len(a):
            out.update(tv_metrics(extra[3:], a))
        out['estimator_cpu_pct_of_core'] = 100.0 * sum(cpu) / max(wall, 1e-9)
        out['wall_s'] = wall
        out['n_procs'] = n_proc
        print('  ' + ', '.join(f'{k}={v:.4g}' if isinstance(v, float) else f'{k}={v}' for k, v in out.items()), flush=True)
        return out, (cols, A), (lcols, L)


def tv_metrics(kind, a):
    """Convergence of v_b and transient pose error after a belt-speed change (a = estimate rows)."""
    t, vb, vt = a[:, 0], a[:, 10], a[:, 11]
    err = np.abs(vb - vt)
    t0 = 3.0 if kind == 'ramp' else TV_EVENT
    # truth completes its change: step at 0.5 m/s^2 ramp, or the end of the slow ramp
    if kind == 'ramp':
        t_truth = 13.0
    else:
        moving = np.where((t >= t0) & (np.abs(vt - vt[t < t0][-1]) > 0.005))[0] if (t < t0).any() else []
        final = vt[-1]
        done = np.where((t >= t0) & (np.abs(vt - final) < 0.005))[0]
        t_truth = float(t[done[0]]) if len(done) else t0
    out = {'tv_event_s': t0, 'tv_truth_done_s': t_truth,
           'vb_steady_rmse_before': float(np.sqrt(np.mean(err[(t > 2.5) & (t < t0)] ** 2)))}

    def settle(tstart):
        for i in np.where(t >= tstart)[0]:
            w = (t >= t[i]) & (t < t[i] + 1.0)
            if w.sum() > 5 and np.all(err[w] < 0.05):
                return float(t[i] - tstart)
        return float('nan')
    out['tconv_from_command_s'] = settle(t0)
    out['tconv_from_truth_done_s'] = settle(t_truth)
    win = (t >= t0) & (t <= t_truth + 6.0)
    ok = win & (a[:, 12] > 0.5)        # while the estimate is valid (lidar update < 0.3 s old)
    out['max_lidar_age_s'] = float(np.max(a[win, 13]))
    out['vb_peak_err'] = float(np.max(err[ok]))
    out['peak_ex_mm'] = float(np.max(np.abs(a[ok, 7])) * 1e3)
    out['peak_ey_mm'] = float(np.max(np.abs(a[ok, 8])) * 1e3)
    out['peak_eyaw_deg'] = float(np.degrees(np.max(np.abs(a[ok, 9]))))
    out['peak_ex_mm_incl_outage'] = float(np.max(np.abs(a[win, 7])) * 1e3)
    out['vb_rmse_after_settle'] = float(np.sqrt(np.mean(err[t > t_truth + 4.0] ** 2)))
    return out


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _yaw(qa, qb, f):
    def yaw(q):
        w, x, y, z = q
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    ya, yb = yaw(qa), yaw(qb)
    return ya + f * _wrap(yb - ya)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_ws/analysis/stage2'))
    ap.add_argument('--only', nargs='*', help='scenario names to run (default: all)')
    ap.add_argument('--duration', type=float, default=20.0)
    ap.add_argument('--tv', action='store_true', help='run the time-varying belt-speed scenarios')
    ap.add_argument('--vb-walk', type=float, help='set the EKF sigma_vb_walk [m/s/sqrt(s)] before the runs')
    ap.add_argument('--tag', default='', help='suffix for the output files')
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'csv'), exist_ok=True)
    rclpy.init()
    r = Runner()
    results = []
    if a.vb_walk is not None:
        from rcl_interfaces.msg import Parameter as PMsg, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        cli = r.create_client(SetParameters, '/treadmill_ekf/set_parameters')
        cli.wait_for_service(20.0)
        pm = PMsg(name='sigma_vb_walk', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=a.vb_walk))
        fut = cli.call_async(SetParameters.Request(parameters=[pm]))
        while not fut.done():
            time.sleep(0.05)
        print(f'EKF sigma_vb_walk = {a.vb_walk}', flush=True)
    for name, belt, inc, extra in (TV_SCENARIOS if a.tv else SCENARIOS):
        if a.only and name not in a.only:
            continue
        try:
            out, (cols, A), (lcols, L) = r.run(name, belt, inc, extra, a.duration)
        except Exception as e:                        # keep going; the table shows the failure
            print(f'  scenario {name} FAILED: {type(e).__name__}: {e}', flush=True)
            r.recording = False
            r.hold[:] = [0.0, 0.0]
            results.append({'scenario': name, 'belt': belt, 'error': str(e)})
            continue
        results.append(out)
        for tag, c, M in (('estimate', cols, A), ('icp', lcols, L)):
            with open(os.path.join(a.out, 'csv', f'{name}{a.tag}_{tag}.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(c)
                w.writerows(M.tolist())
    keys = sorted({k for o in results for k in o}, key=lambda k: (k not in ('scenario', 'belt'), k))
    with open(os.path.join(a.out, 'summary_timevarying%s.csv' % a.tag if a.tv else 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(results)
    r.set_speed(0.0)
    r.set_incline(0.0)
    sys_exit()


def sys_exit():
    import sys
    sys.stdout.flush()
    os._exit(0)
