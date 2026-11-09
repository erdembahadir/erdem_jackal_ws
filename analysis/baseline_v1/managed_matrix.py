#!/usr/bin/env python3
"""Run run_matrix.py under a sim manager: start the headless sim, run until done, restart the sim when a run fails the health check
(scans != 240, real-time factor, lidar-outage / watchdog holds, exception: the run is discarded and re-queued) and every 30 runs regardless.
usage: python3 analysis/baseline_v1/managed_matrix.py [run_matrix.py arguments]   (workspace sourced; do not start the sim yourself)
Every restart and discard goes to <out>/health.log (see run_matrix.py).  Exit code 0 when the matrix is complete.
The sim is started with the sim_mode environment (no zenoh, ROS_DOMAIN_ID=42, localhost discovery)."""
import os
import subprocess
import sys
import time

from sim_session import env, start_sim as _start, stop_sim

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('managed_matrix.py')   # never against the robot: sim_mode environment only

here = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[1:]
out = args[args.index('--out') + 1] if '--out' in args else os.path.join(here, 'matrix')
os.makedirs(out, exist_ok=True)
RESTART_EVERY = 30
if '--restart-every' in args:                              # (test option) restart the sim after this many runs
    i = args.index('--restart-every')
    RESTART_EVERY = int(args[i + 1])
    del args[i:i + 2]


def log(msg):
    line = time.strftime('%Y-%m-%d %H:%M:%S') + ' ' + msg
    print(line, flush=True)
    with open(os.path.join(out, 'health.log'), 'a') as f:
        f.write(line + '\n')


def start_sim(n):
    p = _start(os.path.join(out, f'sim_session_{n}.log'))
    log(f'sim session {n} up (pid {p.pid}, {p.up_seconds:.0f} s)')
    return p


session = 0
while True:
    session += 1
    sim = start_sim(session)
    rc = subprocess.run([sys.executable, os.path.join(here, 'run_matrix.py'), '--max-runs', str(RESTART_EVERY)] + args, env=env).returncode
    stop_sim(sim)
    if rc == 0:
        log(f'matrix complete after {session} sim session(s)')
        sys.exit(0)
    if rc != 3:
        log(f'run_matrix.py exited with code {rc}; restarting the sim')
    else:
        log(f'sim session {session} ended (restart requested)')
