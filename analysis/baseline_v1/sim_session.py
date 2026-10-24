"""Headless sim session helpers (shared by managed_matrix.py and the estimator-eval recorder).

make_env(domain, partition, log_dir) builds the environment of one isolated sim instance: no zenoh, own ROS_DOMAIN_ID, localhost discovery, own Gazebo
transport partition and ROS log dir.  start_sim(logfile, env) launches the sim (server only: gui:=false, rviz:=false) in its own session and waits for the
estimator / control services; stop_sim(p) ends that session only (SIGINT, then SIGKILL of the processes whose session id is the launch's) and removes stale
Fast DDS shared-memory segments that no process uses and that are old enough not to belong to a sim that is just starting.
Several instances can run side by side: their starts are serialised by a file lock (the sim launch regenerates the shared model cache
~/.cache/erdem_treadmill/models), everything else is per instance.
"""
import fcntl
import os
import signal
import subprocess
import sys
import time

SIM = ['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false', 'estimator:=true', 'control:=true', 'auto_capture:=false']
START_LOCK = os.path.expanduser('~/.cache/erdem_treadmill/sim_start.lock')
SHM_MIN_AGE = 120.0                                       # s: younger segments may belong to a sim that is still starting


def make_env(domain=42, partition=None, log_dir=None):
    e = dict(os.environ, ROS_DOMAIN_ID=str(domain), ERDEM_SIM_DOMAIN=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    e.pop('RMW_IMPLEMENTATION', None)
    e.pop('ZENOH_CONFIG_OVERRIDE', None)
    if partition:
        e['GZ_PARTITION'] = partition
    if log_dir:
        os.makedirs(log_dir, exist_ok=True)
        e['ROS_LOG_DIR'] = log_dir
    return e


env = make_env(42)                                         # default instance (single sim, as the sim_mode alias)


def launch(logpath, env=env):
    """Start the sim in its own session and wait for the estimator / control services (does NOT prove the clock bridge works)."""
    logf = open(logpath, 'w')
    p = subprocess.Popen(SIM, env=env, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
    t0 = time.time()
    need = ('/lidar_localizer/capture_reference', '/treadmill_ekf/reset', '/safety_supervisor/reset_estop', '/controller_node/reset')
    while time.time() - t0 < 180:
        svc = subprocess.run(['ros2', 'service', 'list', '--no-daemon'], env=env, capture_output=True, text=True).stdout
        if all(s in svc for s in need):
            p.up_seconds = time.time() - t0
            return p
        time.sleep(3)
    stop_sim(p)
    raise RuntimeError('sim did not come up')


def probe(env=env, timeout=40):
    """ROS /clock advancing and lidar scans arriving in this instance's domain (sim_ready.py)."""
    r = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sim_ready.py'), str(timeout)], env=env,
                       capture_output=True, text=True, timeout=timeout + 30)
    return r.returncode == 0, (r.stdout + r.stderr).strip()


def nudge(env=env):
    """A new participant in the instance's Gazebo partition makes the server re-advertise its topics (see the stall analysis in parallel_runner.md)."""
    subprocess.run(['gz', 'topic', '-l'], env=env, capture_output=True, timeout=30)


def start_sim(logpath, env=env, lock=True, check_ready=True, log=print):
    """Launch one instance and return it only when it is really up: /clock advancing and lidar scans arriving.
    Holds the start lock until then, so the next instance cannot start while this one is still bringing up its bridges.
    Probe failure -> one discovery nudge; still not ready -> this instance's sim is stopped and started again (3 attempts)."""
    os.makedirs(os.path.dirname(START_LOCK), exist_ok=True)
    with open(START_LOCK, 'w') as lk:
        if lock:
            fcntl.flock(lk, fcntl.LOCK_EX)                  # one sim start at a time
        for attempt in range(1, 4):
            t0 = time.time()
            p = launch(logpath, env)
            p.nudged = False
            if not check_ready:
                break
            ok, msg = probe(env, 40)
            if not ok:
                log(f'sim start attempt {attempt}: {msg}; nudging Gazebo discovery')
                nudge(env)
                ok, msg = probe(env, 20)
                p.nudged = ok
                if not ok:
                    log(f'sim start attempt {attempt}: still not ready ({msg}); restarting this instance')
                    stop_sim(p)
                    continue
            break
        else:
            raise RuntimeError('sim did not become ready in 3 attempts')
        p.up_seconds = time.time() - t0
    print(time.strftime('%Y-%m-%d %H:%M:%S') + f' sim up (pid {p.pid}, domain {env.get("ROS_DOMAIN_ID")}, {p.up_seconds:.0f} s' + (', needed a discovery nudge' if p.nudged else '') + ')', flush=True)
    return p


def cleanup_shm():
    """Remove Fast DDS shared-memory segments that no process has open or mapped and that are older than SHM_MIN_AGE."""
    shm = '/dev/shm'
    now = time.time()
    for name in os.listdir(shm):
        path = os.path.join(shm, name)
        if (len(name) in range(12, 17) and all(c in '0123456789abcdef' for c in name)) or 'fastrtps' in name:
            try:
                if now - os.stat(path).st_mtime < SHM_MIN_AGE:
                    continue
                if subprocess.run(['fuser', '-s', path], capture_output=True).returncode == 0:
                    continue
                os.remove(path)
            except OSError:
                pass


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
    cleanup_shm()
