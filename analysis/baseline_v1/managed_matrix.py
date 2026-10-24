#!/usr/bin/env python3
"""Run run_matrix.py under a sim manager, N isolated sim instances in parallel.

usage (workspace sourced; do not start a sim yourself):
  python3 analysis/baseline_v1/managed_matrix.py [--parallel N] [--out DIR] [--data DIR] [run_matrix.py arguments]
  (run_matrix.py --parallel N ... is the same thing)

Each instance i has its own ROS_DOMAIN_ID (--domain-base + i), Gazebo transport partition (erdem_sim_i), ROS_LOG_DIR, working folder
<data>/inst<i>/ (out/, data/, ros_log/, sim_session_*.log) and its own headless sim (server only, no GUI, no RViz); ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.
The instances share the work through claim files (<out>/.claims): each takes the next run of the matrix nobody has taken, a run that fails its health check is
discarded, its claim released and it is redone by any instance.  Health checks per instance (run_matrix.py): 240 scans, real-time factor relative to the median of the
session, no lidar-outage / watchdog holds; a failing run is discarded and the instance's sim restarted; every 30 runs the instance's sim is restarted regardless.
Results are merged into <out>/csv (json) and <data>/csv (full-rate data) at the end (and when the manager is restarted after a crash), health logs into <out>/health.log.
Cleanup is per instance: only the processes of the instance's own launch session are killed, shared-memory segments only if unused and older than 2 min.
No bags are recorded.  Load (CPU, GPU) is sampled every 5 s into <data>/load.csv.  Completion is signalled by the file <out>/done (content "ok" or "incomplete").
Exit code 0 when the matrix is complete.
A sim instance counts as up only when its ROS /clock advances and lidar scans arrive (sim_session.start_sim); the runner has a stall watchdog (no sim-time or scan progress for
60 s, run wall-clock limit) that fails the run, restarts only that instance and retries the run once; a hung runner (no heartbeat) is killed by the manager."""
import fcntl
import glob
import json
import os
import shutil
import subprocess
import sys
import threading
import time

from sim_session import make_env, start_sim, stop_sim

here = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PARALLEL = 1
args = sys.argv[1:]


def pop_opt(name, default=None, cast=str):
    if name in args:
        i = args.index(name)
        v = cast(args[i + 1])
        del args[i:i + 2]
        return v
    return default


N = pop_opt('--parallel', DEFAULT_PARALLEL, int)
DOMAIN_BASE = pop_opt('--domain-base', 50, int)
RESTART_EVERY = pop_opt('--restart-every', 30, int)
out = os.path.abspath(os.path.expanduser(pop_opt('--out', os.path.join(here, 'matrix'))))
data = os.path.abspath(os.path.expanduser(pop_opt('--data', os.path.expanduser('~/erdem_jackal_data/baseline_v1/matrix'))))
os.makedirs(os.path.join(out, 'csv'), exist_ok=True)
os.makedirs(os.path.join(data, 'csv'), exist_ok=True)
claims = os.path.join(out, '.claims')
lock_log = threading.Lock()
active = {}                                                # instance -> (sim process, runner process): the live instances, also used by the abort path
aborting = threading.Event()
HEARTBEAT_GRACE = 240.0                                    # s until the runner's first heartbeat (it waits for the clock, reads the reference params)
HEARTBEAT_STALE = 120.0                                    # s without a heartbeat while the runner is alive = hung runner
t_start = time.time()

# two managers would share domains / partitions: refuse
os.makedirs(os.path.expanduser('~/.cache/erdem_treadmill'), exist_ok=True)
_mgr_lock = open(os.path.expanduser('~/.cache/erdem_treadmill/matrix_manager.lock'), 'w')
try:
    fcntl.flock(_mgr_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    sys.exit('managed_matrix.py: another matrix manager is running (its sims use the same ROS domains / Gazebo partitions)')


def log(msg):
    line = time.strftime('%Y-%m-%d %H:%M:%S') + ' ' + msg
    with lock_log:
        print(line, flush=True)
        with open(os.path.join(out, 'health.log'), 'a') as f:
            f.write(line + '\n')


def wdir(i):
    return os.path.join(data, f'inst{i}')


def merge():
    """Move the instance results into the common folders (idempotent; also picks up leftovers of a crashed manager)."""
    n = 0
    for w in sorted(glob.glob(os.path.join(data, 'inst*'))):
        o, d = os.path.join(w, 'out'), os.path.join(w, 'data')
        for src_dir, dst_dir in ((os.path.join(o, 'csv'), os.path.join(out, 'csv')), (os.path.join(o, 'discarded', 'csv'), os.path.join(out, 'discarded', 'csv')),
                                 (os.path.join(d, 'csv'), os.path.join(data, 'csv')), (os.path.join(d, 'discarded'), os.path.join(data, 'discarded'))):
            for f in glob.glob(os.path.join(src_dir, '*')):
                os.makedirs(dst_dir, exist_ok=True)
                dst = os.path.join(dst_dir, os.path.basename(f))
                if os.path.exists(dst):
                    if 'discarded' in dst_dir:
                        dst += '.' + os.path.basename(w)
                    else:
                        os.remove(f)
                        continue
                shutil.move(f, dst)
                n += f.endswith('.json') and 'discarded' not in f
        hl = os.path.join(o, 'health.log')
        if os.path.exists(hl):
            with lock_log, open(os.path.join(out, 'health.log'), 'a') as f:
                f.write(open(hl).read())
            os.remove(hl)
    return n


def done_json():
    return {os.path.basename(f) for f in glob.glob(os.path.join(out, 'csv', '*.json'))} | {
        os.path.basename(f) for f in glob.glob(os.path.join(data, 'inst*', 'out', 'csv', '*.json'))}


def instance(i, result):
    w = wdir(i)
    for sub in ('out', 'data', 'ros_log'):
        os.makedirs(os.path.join(w, sub), exist_ok=True)
    domain = DOMAIN_BASE + i
    env = make_env(domain, f'erdem_sim_{i}', os.path.join(w, 'ros_log'))
    label = f'inst{i}'
    done_dirs = [os.path.join(out, 'csv')] + [os.path.join(wdir(j), 'out', 'csv') for j in range(N) if j != i]
    session, bad_sessions = 0, 0
    hb = os.path.join(w, 'out', 'heartbeat')
    while not aborting.is_set():
        session += 1
        before = len(done_json())
        sim = None
        try:
            sim = start_sim(os.path.join(w, f'sim_session_{session}.log'), env, log=lambda t: log(f'[{label}] {t}'))
            log(f'[{label}] sim session {session} up (domain {domain}, pid {sim.pid}, {sim.up_seconds:.0f} s)' + (' - needed a Gazebo discovery nudge' if sim.nudged else ''))
            runner = subprocess.Popen([sys.executable, os.path.join(here, 'run_matrix.py'), '--max-runs', str(RESTART_EVERY), '--out', os.path.join(w, 'out'),
                                       '--data', os.path.join(w, 'data'), '--claims', claims, '--done-dirs'] + done_dirs +
                                      ['--instance', label, '--domain', str(domain)] + args, env=env)
            active[i] = (sim, runner)
            t_run = time.time()
            if os.path.exists(hb):
                os.remove(hb)
            while runner.poll() is None:                           # a hung runner (no heartbeat) is killed; the runner's own watchdog handles stalls of the sim
                time.sleep(5)
                ref = os.path.getmtime(hb) if os.path.exists(hb) else t_run
                if time.time() - ref > (HEARTBEAT_STALE if os.path.exists(hb) else HEARTBEAT_GRACE):
                    log(f'[{label}] runner heartbeat lost for {time.time() - ref:.0f} s: killing the runner')
                    runner.kill()
            rc = runner.returncode
        except Exception as e:  # noqa: BLE001
            log(f'[{label}] session {session} failed: {type(e).__name__} {e}')
            rc = -1
        active.pop(i, None)
        if sim is not None:
            stop_sim(sim)
        if aborting.is_set():
            return
        if rc == 0:
            log(f'[{label}] complete after {session} sim session(s)')
            result[i] = 0
            return
        log(f'[{label}] sim session {session} ended (' + ('restart requested' if rc == 3 else f'exit code {rc}') + ')')
        bad_sessions = bad_sessions + 1 if (rc != 3 and len(done_json()) == before) else 0
        if bad_sessions >= 4:
            log(f'[{label}] giving up after {bad_sessions} failed sessions without progress')
            for f in glob.glob(os.path.join(claims, '*')):          # hand its runs back
                if not os.path.basename(f).startswith('retry_') and open(f).read() == label:
                    os.remove(f)
            result[i] = 1
            return


def monitor(stop):
    """CPU (all threads), load average and GPU utilisation / memory every 5 s -> <data>/load.csv"""
    path = os.path.join(data, 'load.csv')
    new = not os.path.exists(path)
    prev = None
    with open(path, 'a') as f:
        if new:
            f.write('time,instances,cpu_pct,load1,gpu_util_pct,gpu_mem_mib\n')
        while not stop.is_set():
            with open('/proc/stat') as s:
                v = list(map(int, s.readline().split()[1:]))
            tot, idle = sum(v), v[3] + v[4]
            cpu = float('nan') if prev is None else 100.0 * (1 - (idle - prev[1]) / max(tot - prev[0], 1))
            prev = (tot, idle)
            g = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used', '--format=csv,noheader,nounits'], capture_output=True, text=True).stdout.strip().split(',')
            f.write(f'{time.time():.0f},{len(active)},{cpu:.1f},{os.getloadavg()[0]:.2f},{g[0].strip() if g[0] else ""},{g[1].strip() if len(g) > 1 else ""}\n')
            f.flush()
            stop.wait(5)


def main():
    if os.path.exists(os.path.join(out, 'done')):
        os.remove(os.path.join(out, 'done'))
    if merge():
        log('merged leftovers of an earlier run')
    shutil.rmtree(claims, ignore_errors=True)
    os.makedirs(claims)
    log(f'matrix manager: {N} instance(s), domains {DOMAIN_BASE}..{DOMAIN_BASE + N - 1}, restart every {RESTART_EVERY} runs, out {out}')
    stop = threading.Event()
    threading.Thread(target=monitor, args=(stop,), daemon=True).start()
    result = {}
    threads = [threading.Thread(target=instance, args=(i, result), daemon=True) for i in range(N)]
    try:
        for t in threads:
            t.start()
        for t in threads:
            t.join()
    except BaseException:
        log('manager interrupted: stopping all instances')
        aborting.set()
        for sim, runner in list(active.values()):               # only this manager's own sessions
            runner.terminate()
            stop_sim(sim)
        for t in threads:
            t.join(timeout=60)
        raise
    finally:
        stop.set()
        merge()
        failed = sorted(os.path.basename(f)[7:] for f in glob.glob(os.path.join(claims, 'failed_*')))
        shutil.rmtree(claims, ignore_errors=True)
    for t in failed:
        log(f'run failed permanently: {t}')
    ok = all(result.get(i) == 0 for i in range(N)) and not failed
    log(f'finished in {time.time() - t_start:.0f} s wall, {len(done_json())} run files, ' + ('complete' if ok else 'INCOMPLETE'))
    with open(os.path.join(out, 'done'), 'w') as f:
        f.write('ok\n' if ok else 'incomplete\n')
    sys.exit(0 if ok else 1)


main()
