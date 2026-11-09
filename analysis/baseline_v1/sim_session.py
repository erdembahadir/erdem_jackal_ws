"""Headless sim session helpers (shared by managed_matrix.py and the estimator-eval recorder).
start_sim(logfile) launches the sim with the sim_mode environment (no zenoh, ROS_DOMAIN_ID=42, localhost discovery) in its own session and waits for the
estimator / control services; stop_sim(p) ends the whole session (SIGINT, then SIGKILL of the session) and removes stale Fast DDS shared-memory segments."""
import os
import signal
import subprocess
import time

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('sim_session.py')   # never against the robot: sim_mode environment only

env = dict(os.environ, ROS_DOMAIN_ID='42', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
env.pop('RMW_IMPLEMENTATION', None)
env.pop('ZENOH_CONFIG_OVERRIDE', None)
SIM = ['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false', 'estimator:=true', 'control:=true', 'auto_capture:=false']


def start_sim(logpath):
    logf = open(logpath, 'w')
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
    print(time.strftime('%Y-%m-%d %H:%M:%S') + f' sim up (pid {p.pid}, {time.time() - t0:.0f} s)', flush=True)
    p.up_seconds = time.time() - t0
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
