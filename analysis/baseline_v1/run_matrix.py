#!/usr/bin/env python3
"""PID baseline v1: the Stage 3 matrix on the final environment (RTX 4070 rendering, scan QoS fix, dt fix, EKF validity fix).

usage (sim up with estimator:=true control:=true auto_capture:=false, workspace sourced):
  python3 analysis/baseline_v1/run_matrix.py [--out analysis/baseline_v1/matrix] [--data ~/erdem_jackal_data/baseline_v1/matrix]
         [--controllers ff_only pid] [--sources estimate oracle] [--only scenario ...] [--repeats 3]
Per-run metrics go to <out>/csv/<tag>.json (git); full-rate recordings to <data>/csv/ (not in git).  Runs whose json
exists are skipped, so an interrupted matrix resumes losing at most one run.  Order: repeat -> scenario -> source -> controller.
"""
import argparse
import glob
import json
import os
import shutil
import sys
import time

from erdem_treadmill_tools.sim_env import require_sim_env

require_sim_env('run_matrix.py')   # checked on the shell as started, before this script sets its own sim variables
import rclpy

# same isolation as the sim_mode alias and sim.launch.py; the runner must not talk to the real robot's zenoh / domain 0
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = '42'
if 'zenoh' in os.environ.get('RMW_IMPLEMENTATION', ''):
    sys.exit('run_matrix.py: RMW_IMPLEMENTATION is zenoh (real-robot env); run sim_mode first')

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(here), 'stage3c'))
from recorder import Recorder3c  # noqa: E402
from erdem_treadmill_sim import eval_stage3 as E  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.join(here, 'matrix'))
ap.add_argument('--data', default=os.path.expanduser('~/erdem_jackal_data/baseline_v1/matrix'))
ap.add_argument('--controllers', nargs='*', default=['ff_only', 'pid'])
ap.add_argument('--sources', nargs='*', default=['estimate', 'oracle'])
ap.add_argument('--only', nargs='*')
ap.add_argument('--repeats', type=int, default=3)
ap.add_argument('--max-runs', type=int, default=0, help='exit with code 3 (= restart the sim) after this many runs in this process; 0 = no limit')
ap.add_argument('--no-health', action='store_true', help='skip the per-run health check (scans, real-time factor relative to the session median, holds)')
ap.add_argument('--scans', type=int, default=240, help='expected lidar scans per run (24 s at 10 Hz)')
ap.add_argument('--min-rtf', type=float, default=0.3, help='absolute floor of the real-time factor (used until --rtf-min-runs runs are in the history)')
ap.add_argument('--rtf-frac', type=float, default=0.8, help='a run is unhealthy when its real-time factor is below this fraction of the median of the previous runs at the same incline in this sim session')
ap.add_argument('--rtf-min-runs', type=int, default=3)
ap.add_argument('--max-retries', type=int, default=2, help='a run failing the health check this often is kept (flagged) instead of re-queued')
ap.add_argument('--x0', type=float, help='setpoint / taught pose x [m]; default: setpoint.x of controller_node in the installed control.yaml')
a = ap.parse_args()
os.makedirs(os.path.join(a.out, 'csv'), exist_ok=True)
rclpy.init()
r = Recorder3c()
r.data_dir = a.data
if a.x0 is None:
    import yaml
    from ament_index_python.packages import get_package_share_directory
    with open(os.path.join(get_package_share_directory('erdem_treadmill_control'), 'config', 'control.yaml')) as f:
        a.x0 = float(yaml.safe_load(f)['controller_node']['ros__parameters']['setpoint']['x'])
r.x0 = a.x0
print(f'setpoint / taught pose x0 = {a.x0} m', flush=True)
# the running nodes must agree with the runner: controller setpoint, and the pose the localizer assumes while the reference is captured
from rcl_interfaces.srv import GetParameters  # noqa: E402

for node, name in (('controller_node', 'setpoint.x'), ('lidar_localizer', 'target_x')):
    cl = r.create_client(GetParameters, f'/{node}/get_parameters')
    got = r.call(cl, GetParameters.Request(names=[name])).values[0].double_value
    if abs(got - a.x0) > 1e-9:
        sys.exit(f'run_matrix.py: {node} {name} = {got} but x0 = {a.x0}: restart the sim with the installed config / pass --x0')


def log(msg):
    line = time.strftime('%Y-%m-%d %H:%M:%S') + ' ' + msg
    print(line, flush=True)
    with open(os.path.join(a.out, 'health.log'), 'a') as f:
        f.write(line + '\n')


def tag_of(s, c, src, k):
    return f'{s[0]}_{c}_{src}_r{k}'


rtf_hist = {}                                              # incline -> real-time factors of the healthy runs of this sim session


def rtf_limit(incline):
    h = rtf_hist.get(incline, [])
    return a.rtf_frac * float(sorted(h)[len(h) // 2]) if len(h) >= a.rtf_min_runs else a.min_rtf


def health(m, rtf):
    """Infrastructure check of one finished run; returns the list of failures (empty = healthy)."""
    bad = []
    if abs(m['lidar_msgs'] - a.scans) > 2:
        bad.append(f"scans {m['lidar_msgs']} (expected {a.scans})")
    lim = rtf_limit(m['incline'])
    if rtf < lim:
        bad.append(f'real-time factor {rtf:.2f} < {lim:.2f} ({a.rtf_frac} x median of {len(rtf_hist.get(m["incline"], []))} previous runs at {m["incline"]} %)' if lim > a.min_rtf else f'real-time factor {rtf:.2f} < {lim:.2f}')
    if m.get('hold_lidar_outage', 0) or m.get('hold_watchdog', 0):
        bad.append(f"holds: lidar_outage {m.get('hold_lidar_outage', 0)}, watchdog {m.get('hold_watchdog', 0)}")
    return bad


def discard(tag, why):
    d = os.path.join(a.out, 'discarded')
    os.makedirs(os.path.join(d, 'csv'), exist_ok=True)
    for f in glob.glob(os.path.join(a.out, 'csv', tag + '.json')):
        shutil.move(f, os.path.join(d, 'csv', os.path.basename(f)))
    dd = os.path.join(a.data, 'discarded')
    os.makedirs(dd, exist_ok=True)
    for f in glob.glob(os.path.join(a.data, 'csv', tag + '[._]*')):
        shutil.move(f, os.path.join(dd, os.path.basename(f)))
    log(f'DISCARD {tag}: {why}')


def retries_inc(tag):
    p = os.path.join(a.out, 'retries.json')
    d = json.load(open(p)) if os.path.exists(p) else {}
    d[tag] = d.get(tag, 0) + 1
    json.dump(d, open(p, 'w'))
    return d[tag]


r.set_bool_params('controller_node', {'hardening.freeze': True, 'hardening.conditional': True, 'hardening.bumpless': True})
RESTART = 3
runs_done = 0


def remaining():
    return any(not os.path.exists(os.path.join(a.out, 'csv', f'{s[0]}_{c}_{src}_r{k}.json'))
               for k in range(1, a.repeats + 1) for s in E.SCENARIOS if (not a.only or s[0] in a.only)
               for src in a.sources for c in a.controllers)


for inc in (0.0, 6.0):
    todo = [(s, c, src, k) for k in range(1, a.repeats + 1) for s in E.SCENARIOS
            if s[3] == inc and (not a.only or s[0] in a.only)
            for src in a.sources for c in a.controllers
            if not os.path.exists(os.path.join(a.out, 'csv', f'{s[0]}_{c}_{src}_r{k}.json'))]
    if not todo:
        continue
    print(f'##### incline {inc} %: {len(todo)} runs', flush=True)
    try:
        r.teach(inc)
    except Exception as e:
        print('teach FAILED', e, flush=True)
        continue
    for s, c, src, k in todo:
        print(f'=== {s[0]} / {c} / {src} / rep {k}', flush=True)
        tag = tag_of(s, c, src, k)
        t_sim, t_wall = r.now(), time.time()
        err = None
        try:
            r.run(s, c, src, k, a.out)
        except Exception as e:
            err = f'{type(e).__name__} {e}'
            print('FAILED', err, flush=True)
            r.recording = False
        rtf = (r.now() - t_sim) / max(time.time() - t_wall, 1e-6)
        runs_done += 1
        if not a.no_health:
            jf = os.path.join(a.out, 'csv', tag + '.json')
            bad = [f'exception {err}'] if err else []
            if not err:
                m = json.load(open(jf))
                m['rtf'] = rtf
                bad = health(m, rtf)
                json.dump(m, open(jf, 'w'))
            if not bad:
                rtf_hist.setdefault(m['incline'], []).append(rtf)
            if bad:
                n = retries_inc(tag)
                if n > a.max_retries:
                    m = json.load(open(jf)) if os.path.exists(jf) else None
                    if m is not None:
                        m['health_failed'] = '; '.join(bad)
                        json.dump(m, open(jf, 'w'))
                    log(f'KEEP {tag} after {n} failures: {bad}')
                else:
                    discard(tag, '; '.join(bad) + f' (failure {n}); restarting the sim and re-queueing')
                    os._exit(RESTART)
        if a.max_runs and runs_done >= a.max_runs and remaining():
            log(f'RESTART requested: {runs_done} runs in this sim session')
            os._exit(RESTART)
r.call(r.sup_reset)
r.set_speed(0.0)
r.set_incline(0.0)
open(os.path.join(a.out, 'done'), 'w').write('ok\n')
os._exit(0)
