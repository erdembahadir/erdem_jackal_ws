#!/usr/bin/env python3
"""PID baseline v1: the Stage 3 matrix on the final environment (RTX 4070 rendering, scan QoS fix, dt fix, EKF validity fix).

usage (sim up with estimator:=true control:=true auto_capture:=false, workspace sourced):
  python3 analysis/baseline_v1/run_matrix.py [--out analysis/baseline_v1/matrix] [--data ~/erdem_jackal_data/baseline_v1/matrix]
         [--controllers ff_only pid] [--sources estimate oracle] [--only scenario ...] [--repeats 3]
Per-run metrics go to <out>/csv/<tag>.json (git); full-rate recordings to <data>/csv/ (not in git).  Runs whose json
exists are skipped, so an interrupted matrix resumes losing at most one run.  Order: repeat -> scenario -> source -> controller.

This is the worker for ONE sim.  `run_matrix.py --parallel N ...` (or managed_matrix.py --parallel N) starts N isolated sim instances (own ROS domain, Gazebo
partition, log dir, output folder) that share the work through claim files (--claims, --done-dirs, --instance, --domain are the worker side of that).
"""
import argparse
import glob
import json
import os
import shutil
import sys
import time


def _early(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


if '--parallel' in sys.argv:                                # N isolated sims: handled by the manager
    i = sys.argv.index('--parallel')
    here0 = os.path.dirname(os.path.abspath(__file__))
    os.execv(sys.executable, [sys.executable, os.path.join(here0, 'managed_matrix.py')] + sys.argv[1:])

import rclpy  # noqa: E402

# same isolation as the sim_mode alias and sim.launch.py; the runner must not talk to the real robot's zenoh / domain 0
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = _early('--domain', '42')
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
ap.add_argument('--domain', default='42', help='ROS_DOMAIN_ID of the sim this runner talks to')
ap.add_argument('--instance', default='', help='label of this sim instance in a parallel run (log prefix, claim owner)')
ap.add_argument('--claims', help='directory of claim files shared by the parallel instances (one file per run being done or finished)')
ap.add_argument('--done-dirs', nargs='*', default=[], help='csv directories whose <tag>.json mean "done" (the other instances / the merged output)')
ap.add_argument('--stall-s', type=float, default=60.0, help='no sim-time progress or no incoming scans for this long (wall s) = the sim is stalled: the run in progress fails, the instance is restarted')
ap.add_argument('--run-timeout', type=float, default=600.0, help='wall-clock limit of one run including its setup (s)')
ap.add_argument('--max-stalls', type=int, default=1, help='a run that stalled this many times is retried once more, after that it is marked failed')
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
    line = time.strftime('%Y-%m-%d %H:%M:%S') + (f' [{a.instance}] ' if a.instance else ' ') + msg
    print(line, flush=True)
    with open(os.path.join(a.out, 'health.log'), 'a') as f:
        f.write(line + '\n')


def tag_of(s, c, src, k):
    return f'{s[0]}_{c}_{src}_r{k}'


def failed_marker(tag):
    return os.path.join(a.claims or a.out, 'failed_' + tag)


def is_done(tag):
    return os.path.exists(failed_marker(tag)) or any(os.path.exists(os.path.join(d, tag + '.json')) for d in [os.path.join(a.out, 'csv')] + a.done_dirs)


def claim(tag):
    """Take a run for this instance (atomic); always succeeds without --claims."""
    if not a.claims:
        return True
    try:
        fd = os.open(os.path.join(a.claims, tag), os.O_CREAT | os.O_EXCL | os.O_WRONLY)
    except FileExistsError:
        return False
    os.write(fd, (a.instance or 'solo').encode())
    os.close(fd)
    return True


def release(tag):
    if a.claims:
        try:
            os.remove(os.path.join(a.claims, tag))
        except FileNotFoundError:
            pass


def release_stale_claims():
    """Claims this instance still holds from a previous runner process (crash, restart) for runs that never finished."""
    if not a.claims:
        return
    for f in os.listdir(a.claims):
        p = os.path.join(a.claims, f)
        if f.startswith(('retry_', 'failed_', 'stall_')) or not os.path.isfile(p):
            continue
        try:
            owner = open(p).read()
        except OSError:
            continue
        if owner == (a.instance or 'solo') and not is_done(f):
            os.remove(p)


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
    release(tag)                                            # any instance may redo it
    dd = os.path.join(a.data, 'discarded')
    os.makedirs(dd, exist_ok=True)
    for f in glob.glob(os.path.join(a.data, 'csv', tag + '[._]*')):
        shutil.move(f, os.path.join(dd, os.path.basename(f)))
    log(f'DISCARD {tag}: {why}')


def retries_inc(tag):
    if a.claims:                                            # shared count: the re-queued run may land on another instance
        p = os.path.join(a.claims, 'retry_' + tag)
        with open(p, 'a') as f:
            f.write('x\n')
        return len(open(p).read().split())
    p = os.path.join(a.out, 'retries.json')
    d = json.load(open(p)) if os.path.exists(p) else {}
    d[tag] = d.get(tag, 0) + 1
    json.dump(d, open(p, 'w'))
    return d[tag]


# ---- stall watchdog: sim time and scans must keep coming; one run must not take longer than --run-timeout
from sensor_msgs.msg import PointCloud2  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
import threading  # noqa: E402

scan_count = [0]
r.create_subscription(PointCloud2, '/j100_0000/sensors/lidar3d_0/points', lambda m: scan_count.__setitem__(0, scan_count[0] + 1),
                      QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
current = {'tag': None, 't0': None, 'picked': None}


def stalled(why):
    tag = current['tag']
    log(f'STALL {tag or "(no run in progress)"}: {why}')
    if tag:
        p = os.path.join(a.claims or a.out, 'stall_' + tag)
        with open(p, 'a') as f:
            f.write('x\n')
        n = len(open(p).read().split())
        if n > a.max_stalls:
            open(failed_marker(tag), 'w').write(why + '\n')
            log(f'FAILED {tag}: stalled {n} times, giving up on this run')
        else:
            discard(tag, f'stall ({why}); restarting the sim and retrying once')
    elif current['picked']:
        release(current['picked'])
    os._exit(RESTART)


def watchdog():
    last, t_sim, t_scan, last_scans = r.now(), time.time(), time.time(), scan_count[0]
    while True:
        time.sleep(5)
        try:
            open(os.path.join(a.out, 'heartbeat'), 'w').write(f'{time.time():.0f}\n')
        except OSError:
            pass
        now_sim, now = r.now(), time.time()
        if now_sim != last:
            last, t_sim = now_sim, now
        if scan_count[0] != last_scans:
            last_scans, t_scan = scan_count[0], now
        if now - t_sim > a.stall_s:
            stalled(f'sim time stopped for {now - t_sim:.0f} s')
        if now - t_scan > a.stall_s:
            stalled(f'no lidar scans for {now - t_scan:.0f} s')
        if current['t0'] and now - current['t0'] > a.run_timeout:
            stalled(f'run exceeded {a.run_timeout:.0f} s wall clock')


threading.Thread(target=watchdog, daemon=True).start()

r.set_bool_params('controller_node', {'hardening.freeze': True, 'hardening.conditional': True, 'hardening.bumpless': True})
RESTART = 3
runs_done = 0


def all_runs():
    """Every run of the matrix in the order: incline -> repeat -> scenario -> source -> controller."""
    return [(s, c, src, k) for inc in (0.0, 6.0) for k in range(1, a.repeats + 1) for s in E.SCENARIOS
            if s[3] == inc and (not a.only or s[0] in a.only) for src in a.sources for c in a.controllers]


def remaining():
    return any(not is_done(tag_of(*r_)) for r_ in all_runs())


release_stale_claims()
skip_tags = set()                                           # runs that failed for good in this process (no endless retry)
cur_inc = None
n_total = len(all_runs())
while True:
    picked, waiting = None, False
    for run_ in all_runs():
        tg = tag_of(*run_)
        if is_done(tg) or tg in skip_tags:
            continue
        if claim(tg):
            picked = run_
            break
        waiting = True                                      # undone and claimed by another instance
    if picked is None:
        if waiting:
            time.sleep(10)                                  # the others may still fail and release their run
            continue
        break
    s, c, src, k = picked
    current['picked'] = tag_of(*picked)
    current['tag'], current['t0'] = None, time.time()           # setup / teach also counts against the wall-clock limit
    if s[3] != cur_inc:
        print(f'##### incline {s[3]} %: {sum(1 for r_ in all_runs() if not is_done(tag_of(*r_)))} of {n_total} runs left', flush=True)
        try:
            r.teach(s[3])
            cur_inc = s[3]
        except Exception as e:
            print('teach FAILED', e, flush=True)
            release(tag_of(*picked))
            log('RESTART requested: teach failed')
            os._exit(RESTART)
    print(f'=== {s[0]} / {c} / {src} / rep {k}', flush=True)
    tag = tag_of(s, c, src, k)
    current['tag'], current['t0'] = tag, time.time()
    t_sim, t_wall = r.now(), time.time()
    err = None
    try:
        r.run(s, c, src, k, a.out)
    except Exception as e:
        err = f'{type(e).__name__} {e}'
        print('FAILED', err, flush=True)
        r.recording = False
        if a.no_health:
            skip_tags.add(tag)
    rtf = (r.now() - t_sim) / max(time.time() - t_wall, 1e-6)
    current['tag'], current['t0'] = None, None
    runs_done += 1
    if not a.no_health:
        jf = os.path.join(a.out, 'csv', tag + '.json')
        bad = [f'exception {err}'] if err else []
        if not err:
            m = json.load(open(jf))
            m['rtf'] = rtf
            m['instance'] = a.instance or 'solo'
            m['wall_s'] = time.time() - t_wall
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
                skip_tags.add(tag)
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
