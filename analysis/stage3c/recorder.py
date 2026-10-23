"""Stage 3c: Runner3 plus full-rate recording of everything the diagnosis needs.

Per run it also writes <tag>_x.npz with
  lidar  : sim time, scan stamp, valid, fitness, inlier ratio, num inliers, converged, iterations, Hessian eigenvalues per inlier (3, ascending)   (/treadmill/lidar_pose)
  est    : sim time, stamp, x, y, yaw, belt speed, valid, lidar_age, icp_fitness                     (/treadmill/estimate)
  sup    : sim time, state code 0 normal / 1 hold / 2 estop                                          (/treadmill/supervisor_status)
  dbg    : sim time, ex, ey, eyaw, i_x, p_x, v_cmd, valid, freeze, reentry, jump_count, mode code   (/treadmill/control_debug)
  events : (sim time, 'hold|estop|resume,cause')
  rej    : (sim time, text) lidar measurements rejected by the EKF (/treadmill/lidar_rejects)
Data hygiene: if `data_dir` is set, every full-rate file (<tag>.csv, _cmd.csv, _dbg.csv, _x.npz) goes to <data_dir>/csv/
(outside git, e.g. ~/erdem_jackal_data/<stage>/...) and only <tag>.json (per-run metrics) stays in <out_dir>/csv/.
and stores the controller hardening switches in the json.  Not a ROS package: run with the workspace sourced.
"""
import json
import os
import shutil

import numpy as np
from rcl_interfaces.msg import Parameter as PMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import String

from erdem_treadmill_msgs.msg import LidarPose
from erdem_treadmill_sim import eval_stage3 as E

MODES = {'run': 0, 'low_speed': 1, 'ff': 2, 'invalid': 3}
SUP = {'normal': 0, 'hold': 1, 'estop': 2}


class Recorder3c(E.Runner3):

    def __init__(self):
        super().__init__()
        for k in ('lidar', 'estx', 'sup', 'dbgx', 'rej'):
            self.rec[k] = []
        self.data_dir = None
        self.create_subscription(String, '/treadmill/lidar_rejects', self._on_rej, 100)
        self.create_subscription(LidarPose, '/treadmill/lidar_pose', self._on_lidar, 50)
        self.create_subscription(String, '/treadmill/supervisor_status', self._on_sup, 50)
        self.create_subscription(E.TreadmillEstimate, '/treadmill/estimate', self._on_estx, 50)
        self.create_subscription(E.ControlDebug, '/treadmill/control_debug', self._on_dbgx, 50)
        self.hardening = {}

    @staticmethod
    def _stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _on_lidar(self, m):
        if self.recording:
            self.rec['lidar'].append((self.now(), self._stamp(m), float(m.valid), m.fitness, m.inlier_ratio,
                                      m.num_inliers, float(m.converged), m.iterations, *m.eigenvalues))

    def _on_rej(self, m):
        if self.recording:
            self.rec['rej'].append((self.now(), m.data))

    def _on_sup(self, m):
        if self.recording:
            self.rec['sup'].append((self.now(), SUP.get(m.data, -1)))

    def _on_estx(self, m):
        if self.recording:
            self.rec['estx'].append((self.now(), self._stamp(m), m.x, m.y, m.yaw, m.belt_speed, float(m.valid),
                                     m.lidar_age, m.icp_fitness))

    def _on_dbgx(self, m):
        if self.recording:
            self.rec['dbgx'].append((self.now(), m.ex, m.ey, m.eyaw, m.i_x, m.p_x, m.v_cmd, float(m.valid),
                                     float(m.freeze), float(m.reentry), m.jump_count, MODES.get(m.mode, -1)))

    def set_bool_params(self, node, values):
        pms = [PMsg(name=k, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(v)))
               for k, v in values.items()]
        res = self.call(self.params[node], SetParameters.Request(parameters=pms))
        assert all(r.successful for r in res.results), res
        self.hardening.update(values)

    def metrics(self, scen, ctrl, source, rep, t_start, out_dir, tag):
        out = super().metrics(scen, ctrl, source, rep, t_start, out_dir, tag)
        arr = {k: np.array(self.rec[k], dtype=float).reshape(len(self.rec[k]), -1) for k in ('lidar', 'estx', 'sup', 'dbgx')}
        for k in arr:
            if len(arr[k]):
                arr[k][:, 0] -= t_start
                if k in ('lidar', 'estx'):
                    arr[k][:, 1] -= t_start
        ev = np.array([(e[0] - t_start, e[1]) for e in self.rec['event']], dtype=object)
        rej = [(r[0] - t_start, r[1]) for r in self.rec['rej']]
        heavy = os.path.join(self.data_dir or out_dir, 'csv')
        os.makedirs(heavy, exist_ok=True)
        np.savez_compressed(os.path.join(heavy, tag + '_x.npz'), lidar=arr['lidar'], est=arr['estx'],
                            sup=arr['sup'], dbg=arr['dbgx'], events=ev, rej=np.array(rej, dtype=object))
        out['jump_events'] = int(arr['dbgx'][-1, 10] - arr['dbgx'][0, 10]) if len(arr['dbgx']) else 0
        out['reentry_frac'] = float(np.mean(arr['dbgx'][:, 9])) if len(arr['dbgx']) else float('nan')
        out['lidar_msgs'] = len(arr['lidar'])
        out['rej_icp_invalid'] = sum(1 for _, r in rej if r.startswith('icp_invalid'))
        out['rej_not_converged'] = sum(1 for _, r in rej if r.startswith('icp_invalid,not_converged'))
        out['rej_gate_chi2'] = sum(1 for _, r in rej if r.startswith('gate_chi2'))
        out['rej_stale_scan'] = sum(1 for _, r in rej if r.startswith('stale_scan'))
        out['reject_log'] = [f'{t:.2f}s {r}' for t, r in rej[:40]]
        out.update({f'h_{k}': bool(v) for k, v in self.hardening.items()})
        with open(os.path.join(out_dir, 'csv', tag + '.json'), 'w') as f:
            json.dump(out, f)
        if self.data_dir:                       # move the full-rate files written by Runner3.metrics out of the repo
            for suf in ('.csv', '_cmd.csv', '_dbg.csv'):
                src = os.path.join(out_dir, 'csv', tag + suf)
                if os.path.exists(src):
                    shutil.move(src, os.path.join(heavy, tag + suf))
        return out
