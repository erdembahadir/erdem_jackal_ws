#!/usr/bin/env python3
"""Run run_matrix.py under a sim manager: start the headless sim, run until done, restart the sim when a run fails the health check
(scans != 240, real-time factor, lidar-outage / watchdog holds, exception: the run is discarded and re-queued) and every 30 runs regardless.
usage: python3 analysis/baseline_v1/managed_matrix.py [run_matrix.py arguments]   (workspace sourced; do not start the sim yourself)
Every restart and discard goes to <out>/health.log (see run_matrix.py).  Exit code 0 when the matrix is complete.
The sim is started with the sim_mode environment (no zenoh, ROS_DOMAIN_ID=42, localhost discovery)."""
import os
import signal
import subprocess
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[1:]
out = args[args.index('--out') + 1] if '--out' in args else os.path.join(here, 'matrix')
os.makedirs(out, exist_ok=True)
RESTART_EVERY = 30
if '--restart-every' in args:                              # (test option) restart the sim after this many runs
    i = args.index('--restart-every')
    RESTART_EVERY = int(args[i + 1])
    del args[i:i + 2]
env = dict(os.environ, ROS_DOMAIN_ID='42', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
env.pop('RMW_IMPLEMENTATION', None)
env.pop('ZENOH_CONFIG_OVERRIDE', None)
SIM = ['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false', 'estimator:=true', 'control:=true', 'auto_capture:=false']


def log(msg):
    line = time.strftime('%Y-%m-%d %H:%M:%S') + ' ' + msg
    print(line, flush=True)
    with open(os.path.join(out, 'health.log'), 'a') as f:
        f.write(line + '\n')


def start_sim(n):
    logf = open(os.path.join(out, f'sim_session_{n}.log'), 'w')
    p = subprocess.Popen(SIM, env=env, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
    t0 = time.time()
    need = ('/lidar_localizer/capture_reference', '/treadmill_ekf/reset', '/safety_supervisor/reset_estop', '/controller_node/reset')
    while time.time() - t0 < 180:
        svc = subprocess.run(['ros2', 'service', 'list', '--no-daemon'], env=env, capture_output=True, text=True).stdout
        if all(s in svc for s in need):
            break
        time.sleep(3)
    else:
        raise RuntimeError('sim did not come up')
    time.sleep(15)                                         # sensors streaming, lidar bridge up
    log(f'sim session {n} up (pid {p.pid}, {time.time() - t0:.0f} s)')
    return p


def stop_sim(p):
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=30)
    except Exception:
        pass
    # everything the launch started shares its session id; kill the rest of the session (and nothing else on the machine)
    ps = subprocess.run(['ps', '-eo', 'pid,sid'], capture_output=True, text=True).stdout.split('\n')[1:]
    for line in ps:
        f = line.split()
        if len(f) == 2 and int(f[1]) == p.pid:
            try:
                os.kill(int(f[0]), signal.SIGKILL)
            except ProcessLookupError:
                pass
    time.sleep(5)
    # a SIGKILLed Fast DDS participant leaves its shared-memory segments in /dev/shm; they pile up (172 after ~45 sessions) and made
    # discovery flaky.  Remove the ones no process uses.
    shm = '/dev/shm'
    for name in os.listdir(shm):
        path = os.path.join(shm, name)
        if (len(name) in range(12, 17) and all(c in '0123456789abcdef' for c in name)) or 'fastrtps' in name:
            if subprocess.run(['fuser', '-s', path], capture_output=True).returncode != 0:
                try:
                    os.remove(path)
                except OSError:
                    pass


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
