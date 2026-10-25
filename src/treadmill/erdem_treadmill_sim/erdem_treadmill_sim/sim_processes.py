"""Find and stop the processes of our simulator (used by sim_kill and by sim.launch.py's start check).

A process belongs to "our sim" in ROS domain D when its environment has ROS_DOMAIN_ID=D and it is a ROS / Gazebo
process (executable from /opt/ros or from this workspace's install, gz sim, ros2 launch / run, rviz2), or when it is
a gz sim server of our world (lab_treadmill) in the same GZ_PARTITION.  Shells, editors, tmux etc. are never matched
even if they carry the sim environment (a terminal after `sim_mode`).
"""
import os
import re
import signal
import subprocess
import time

SIM_DOMAIN = '42'                      # sim.launch.py and the sim_mode alias
WORLD_FILE = 'lab_treadmill.sdf'
ROS_PROC = re.compile(r'(^|/)(ros2|rviz2)( |$)|/opt/ros/|/erdem_jackal_ws/install/|(^|/)gz sim|ruby.*\bgz\b|gz-sim|parameter_bridge')
SHELLS = {'bash', 'sh', 'zsh', 'fish', 'tmux', 'screen', 'sudo', 'ssh', 'code', 'vim', 'nvim', 'less', 'tail', 'claude'}


def _read(pid, name):
    try:
        with open(f'/proc/{pid}/{name}', 'rb') as f:
            return f.read()
    except OSError:
        return b''


def _ancestors():
    out, pid = set(), os.getpid()
    while pid > 1:
        out.add(pid)
        stat = _read(pid, 'stat').decode(errors='ignore')
        try:
            pid = int(stat.rsplit(')', 1)[1].split()[1])
        except (IndexError, ValueError):
            break
    return out


def sim_processes(domain=SIM_DOMAIN, partition=None):
    """[(pid, cmdline)] of our sim's processes in this ROS domain (own process tree excluded)."""
    if partition is None:
        partition = os.environ.get('GZ_PARTITION', '')
    skip = _ancestors()
    uid = os.getuid()
    found = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) in skip:
            continue
        pid = int(d)
        try:
            if os.stat(f'/proc/{pid}').st_uid != uid:
                continue
        except OSError:
            continue
        cmd = _read(pid, 'cmdline').replace(b'\0', b' ').decode(errors='ignore').strip()
        if not cmd:
            continue
        exe = os.path.basename(cmd.split()[0])
        if exe in SHELLS:
            continue
        env = dict(kv.split('=', 1) for kv in _read(pid, 'environ').decode(errors='ignore').split('\0') if '=' in kv)
        ours = env.get('ROS_DOMAIN_ID') == domain and ROS_PROC.search(cmd)
        gz_world = WORLD_FILE in cmd and 'gz' in cmd and env.get('GZ_PARTITION', '') == partition
        if ours or gz_world:
            found.append((pid, cmd))
    return found


def running_sim(domain=SIM_DOMAIN):
    """pids of a running sim (its treadmill_interface or gz server) in this domain; [] when none."""
    return [(p, c) for p, c in sim_processes(domain)
            if 'erdem_treadmill_sim/treadmill_interface' in c or WORLD_FILE in c]


def kill_sim(domain=SIM_DOMAIN, log=print):
    """SIGINT to the launch, then SIGTERM, then SIGKILL; remove unused Fast DDS shared memory. Returns what is left."""
    procs = sim_processes(domain)
    if not procs:
        log(f'no sim processes in ROS domain {domain}')
    launches = [p for p, c in procs if 'ros2 launch' in c or ' launch ' in c]
    for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        targets = launches if sig == signal.SIGINT and launches else [p for p, _ in sim_processes(domain)]
        if not targets:
            break
        log(f'{signal.Signals(sig).name} -> {len(targets)} process(es)')
        for p in targets:
            try:
                os.kill(p, sig)
            except ProcessLookupError:
                pass
        end = time.time() + wait
        while time.time() < end and sim_processes(domain):
            time.sleep(0.5)
    clean_shm(log)
    return sim_processes(domain)


def clean_shm(log=print):
    """Remove Fast DDS shared-memory segments of this user that no process has open (left by killed participants)."""
    shm, n = '/dev/shm', 0
    uid = os.getuid()
    for name in os.listdir(shm):
        path = os.path.join(shm, name)
        fastdds = 'fastrtps' in name or 'fast_datasharing' in name or \
            (len(name) in range(12, 17) and all(c in '0123456789abcdef' for c in name))
        try:
            if not fastdds or os.stat(path).st_uid != uid:
                continue
        except OSError:
            continue
        if subprocess.run(['fuser', '-s', path], capture_output=True).returncode != 0:
            try:
                os.remove(path)
                n += 1
            except OSError:
                pass
    log(f'removed {n} unused Fast DDS shared-memory segment(s)')


def main():
    import argparse
    ap = argparse.ArgumentParser(description='Stop our Gazebo sim and all its ROS nodes, clean Fast DDS shared memory, '
                                             'print what is left.')
    ap.add_argument('--domain', default=SIM_DOMAIN, help=f'ROS_DOMAIN_ID of the sim (default {SIM_DOMAIN}, as sim_mode)')
    ap.add_argument('--list', action='store_true', help='only list the processes')
    a = ap.parse_args()
    if a.list:
        for p, c in sim_processes(a.domain):
            print(p, c[:150])
        return
    left = kill_sim(a.domain)
    gz = [c for c in (subprocess.run(['pgrep', '-af', 'gz sim'], capture_output=True, text=True).stdout or '').splitlines()
          if 'pgrep' not in c]
    print(f'left in domain {a.domain}: {len(left)}')
    for p, c in left:
        print('  ', p, c[:150])
    print(f'gz sim processes on this machine (any domain): {len(gz)}')
    for c in gz:
        print('  ', c[:150])
    raise SystemExit(1 if left else 0)


if __name__ == '__main__':
    main()
