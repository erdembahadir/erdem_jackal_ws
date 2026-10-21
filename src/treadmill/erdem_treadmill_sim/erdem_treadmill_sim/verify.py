"""Stage 1 verification against Gazebo ground truth.

  verify_treadmill box [--speeds 0.3 0.8]   test box carried by the belt
  verify_treadmill incline [--percent 6]    deck pitch vs command
  verify_treadmill robot                    robot drift with / without cmd_vel (needs robot:=true)
  verify_treadmill lidar [--scans 10]       which treadmill parts the lidar hits (needs robot:=true)

Run against a running sim (ros2 launch erdem_treadmill_sim sim.launch.py gui:=false).
Commands go through the ROS interface topics; truth comes from gz /world/lab_treadmill/
dynamic_pose/info (gz-transport python), time is sim time.
"""
import argparse
import os

# small matmuls: avoid BLAS thread oversubscription while the simulator loads the CPU
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import math
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

from erdem_treadmill_description.treadmill_model import build_geometry, load_params
from erdem_treadmill_msgs.msg import TreadmillState

WORLD = 'lab_treadmill'
ROBOT = 'j100_0000/robot'
NS = 'j100_0000'


def quat_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_to_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), \
        math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class GroundTruth:
    """Latest and recent poses by entity name from gz dynamic_pose/info."""

    def __init__(self, names):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self.names = set(names)
        self.lock = threading.Lock()
        self.series = {n: [] for n in names}      # name -> [(t, pos[3], quat[4])]
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self._cb)

    def _cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            for p in msg.pose:
                if p.name in self.names:
                    self.series[p.name].append(
                        (t, np.array([p.position.x, p.position.y, p.position.z]),
                         (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)))
                    del self.series[p.name][:-4000]

    def latest(self, name):
        with self.lock:
            return self.series[name][-1] if self.series[name] else None

    def window(self, name, t0, t1):
        with self.lock:
            return [s for s in self.series[name] if t0 <= s[0] <= t1]


class Harness(Node):

    def __init__(self, names):
        super().__init__('verify_treadmill', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.gt = GroundTruth(names)
        self.state = None
        self.pub_speed = self.create_publisher(Float64, '/treadmill/cmd_speed', 10)
        self.pub_incline = self.create_publisher(Float64, '/treadmill/cmd_incline', 10)
        self.create_subscription(TreadmillState, '/treadmill/state', self._on_state, 10)
        self._spin = threading.Thread(target=rclpy.spin, args=(self,), daemon=True)
        self._spin.start()
        while self.now() == 0.0:          # wait for /clock
            time.sleep(0.05)

    def _on_state(self, msg):
        self.state = msg

    def now(self):
        """Sim time [s] (use_sim_time); 0 until /clock arrives."""
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_sim(self, seconds):
        while self.now() == 0.0:
            time.sleep(0.1)
        t0 = self.now()
        while self.now() - t0 < seconds:
            time.sleep(0.02)

    def wait_for(self, cond, timeout_sim, what):
        t0 = self.now()
        while not cond():
            if self.now() - t0 > timeout_sim:
                raise TimeoutError(what)
            time.sleep(0.05)

    def _command(self, pub, value, matches, what):
        """Publish until the interface reports it accepted the command (discovery can lag)."""
        t0 = self.now()
        while self.state is None or not matches(self.state):
            pub.publish(Float64(data=float(value)))
            time.sleep(0.1)
            if self.now() - t0 > 15.0:
                raise TimeoutError(what)

    def set_speed(self, v):
        self._command(self.pub_speed, v, lambda s: abs(s.speed_target - v) < 1e-9, 'speed target')
        self.wait_for(lambda: abs(self.state.speed - v) < 1e-9, 30.0, 'speed ramp')

    def set_incline(self, pct):
        self._command(self.pub_incline, pct, lambda s: abs(s.incline_target - pct) < 1e-9,
                      'incline target')
        self.wait_for(lambda: abs(self.state.incline - pct) < 1e-9, 60.0, 'incline ramp')


def gz_service(service, reqtype, req, reptype='gz.msgs.Boolean'):
    r = subprocess.run(['gz', 'service', '-s', service, '--reqtype', reqtype, '--reptype',
                        reptype, '--timeout', '5000', '--req', req],
                       capture_output=True, text=True)
    return r.stdout.strip()


def spawn_box(name, x, y, z):
    sdf = f'''<sdf version="1.9"><model name="{name}"><link name="l">
<inertial><mass>1.0</mass><inertia><ixx>0.0042</ixx><iyy>0.0042</iyy><izz>0.0067</izz>
<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="c"><geometry><box><size>0.2 0.2 0.1</size></box></geometry></collision>
<visual name="v"><geometry><box><size>0.2 0.2 0.1</size></box></geometry></visual>
</link></model></sdf>'''
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
        f.write(sdf)
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', f.name, '-name', name,
                    '-x', str(x), '-y', str(y), '-z', str(z)], capture_output=True)
    os.unlink(f.name)


def remove_model(name):
    gz_service(f'/world/{WORLD}/remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')


def set_pose(name, x, y, z, yaw=0.0):
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    gz_service(f'/world/{WORLD}/set_pose', 'gz.msgs.Pose',
               f'name: "{name}" position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{x: 0 y: 0 z: {qz} w: {qw}}}')


def fit_velocity(samples):
    """Least-squares d(position)/dt over (t, pos, quat) samples -> (3,) m/s, rms residual."""
    t = np.array([s[0] for s in samples])
    p = np.array([s[1] for s in samples])
    A = np.vstack([t - t[0], np.ones_like(t)]).T
    coef, *_ = np.linalg.lstsq(A, p, rcond=None)
    res = p - A @ coef
    return coef[0], float(np.sqrt((res ** 2).mean())), len(samples), t[-1] - t[0]


# ---------------------------------------------------------------- box

def cmd_box(args):
    h = Harness(['test_box'])
    for v in args.speeds:
        h.set_speed(0.0)
        h.set_speed(v)
        h.wait_sim(0.5)
        spawn_box('test_box', 0.6, 0.0, 0.25)
        h.wait_for(lambda: h.gt.latest('test_box') is not None, 10, 'box spawn')
        h.wait_sim(0.5)                       # settle on the belt, grip
        t0 = h.now()
        h.wait_sim(0.8)
        s = h.gt.window('test_box', t0, h.now())
        vel, rms, n, span = fit_velocity(s)
        print(f'belt cmd {v:.2f} m/s -> box velocity x={vel[0]:+.4f} y={vel[1]:+.4f} '
              f'z={vel[2]:+.4f} m/s  (|v|={abs(vel[0]):.4f}, error {abs(vel[0]) - v:+.4f}, '
              f'{n} samples over {span:.2f} s, fit rms {rms * 1000:.2f} mm, '
              f'box x {s[0][1][0]:+.3f} -> {s[-1][1][0]:+.3f})')
        remove_model('test_box')
        h.set_speed(0.0)
    rclpy.shutdown()


# ---------------------------------------------------------------- incline

def cmd_incline(args):
    h = Harness(['deck', 'belt'])
    pct = args.percent
    expected = math.degrees(math.atan(pct / 100.0))
    h.set_incline(pct)
    h.wait_sim(args.settle)
    t1 = h.now()
    s = h.gt.window('deck', t1 - 1.0, t1)
    pitches, rises = [], []
    for _, pos, q in s:
        R = quat_to_rot(q)
        fwd = R @ np.array([1.0, 0.0, 0.0])
        pitches.append(math.degrees(math.asin(np.clip(fwd[2], -1, 1))))   # + = front up
    pitch = float(np.mean(pitches))
    bs = h.gt.window('belt', t1 - 1.0, t1)
    # belt front-edge height from the belt link pose: centre + R*(L/2,0,t/2)
    p = load_params(os.path.join(get_package_share_directory('erdem_treadmill_description'),
                                 'config', 'treadmill.yaml'))
    L, t = p['belt']['length'], p['belt']['thickness']
    front = [pos + quat_to_rot(q) @ np.array([L / 2, 0, t / 2]) for _, pos, q in bs]
    rear = [pos + quat_to_rot(q) @ np.array([-L / 2, 0, t / 2]) for _, pos, q in bs]
    rise = float(np.mean([f[2] - r[2] for f, r in zip(front, rear)]))
    print(f'incline cmd {pct:.1f} % -> expected pitch {expected:.3f} deg')
    print(f'  deck pitch (front up positive): {pitch:+.3f} deg  (std over 1 s '
          f'{np.std(pitches):.4f}, error {pitch - expected:+.3f} deg)')
    print(f'  belt surface front-rear rise {rise:.4f} m over {L} m -> '
          f'{100 * rise / math.sqrt(L * L - rise * rise):.3f} % (expected {pct:.3f} %)')
    h.set_incline(0.0)
    rclpy.shutdown()


# ---------------------------------------------------------------- robot

def cmd_robot(args):
    from geometry_msgs.msg import TwistStamped
    h = Harness([ROBOT])
    cmd = h.create_publisher(TwistStamped, f'/{NS}/cmd_vel', 10)

    def send(vx):
        m = TwistStamped()
        m.header.stamp = h.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(vx)
        cmd.publish(m)

    h.wait_for(lambda: h.gt.latest(ROBOT) is not None, 60, 'robot pose')
    speed = args.speed

    hold = [0.0]                                   # cmd_vel.x streamed at 20 Hz
    h.create_timer(0.05, lambda: send(hold[0]))

    def run(label, vx, duration, start_x):
        hold[0] = 0.0
        h.set_speed(0.0)
        set_pose(ROBOT, start_x, 0.0, 0.25)
        h.wait_sim(2.0)                            # settle on the stopped belt
        hold[0] = vx
        h.set_speed(speed)                         # belt ramps up (cmd_vel already active)
        h.wait_sim(0.3)
        t0 = h.now()
        h.wait_sim(duration)
        s = h.gt.window(ROBOT, t0, h.now())
        vel, rms, n, span = fit_velocity(s)
        xs = [p[1][0] for p in s]
        print(f'{label}: belt {speed:.2f} m/s, cmd_vel.x {vx:.2f} -> robot world velocity '
              f'x={vel[0]:+.4f} y={vel[1]:+.4f} m/s over {span:.1f} s '
              f'(x {xs[0]:+.3f} -> {xs[-1]:+.3f}, y end {s[-1][1][1]:+.4f}, '
              f'fit rms {rms * 1000:.1f} mm, {n} samples)')
        hold[0] = 0.0

    run('zero cmd_vel', 0.0, args.drift_window, 0.40)
    run('cmd_vel = belt speed', speed, args.duration, 0.0)
    h.set_speed(0.0)
    rclpy.shutdown()


# ---------------------------------------------------------------- lidar

def surface_parts_from_world():
    """Static boxes/cylinders of the room: [(name, center, R, shape, size)]."""
    path = os.path.join(get_package_share_directory('erdem_treadmill_sim'), 'worlds',
                        'lab_treadmill.sdf')
    out = []
    for m in ET.parse(path).getroot().iter('model'):
        if m.find('static') is None:
            continue
        pose = [float(v) for v in m.find('pose').text.split()] if m.find('pose') is not None \
            else [0.0] * 6
        for col in m.iter('collision'):
            cp = col.find('pose')
            cpose = [float(v) for v in cp.text.split()] if cp is not None else [0.0] * 6
            R = rpy_to_rot(*pose[3:]) @ rpy_to_rot(*cpose[3:])
            c = np.array(pose[:3]) + rpy_to_rot(*pose[3:]) @ np.array(cpose[:3])
            g = col.find('geometry')
            if g.find('box') is not None:
                size = [float(v) for v in g.find('box/size').text.split()]
                out.append((m.get('name'), c, R, 'box', size))
            elif g.find('cylinder') is not None:
                size = [float(g.find('cylinder/radius').text), float(g.find('cylinder/length').text)]
                out.append((m.get('name'), c, R, 'cylinder', size))
    return out


def surface_distance(P, c, R, shape, size):
    """Distance from points P (N,3) to the surface of an oriented box/cylinder."""
    q = (P - c) @ R                               # into the part frame
    if shape == 'box':
        d = np.abs(q) - np.array(size) / 2
        outside = np.linalg.norm(np.maximum(d, 0), axis=1)
        inside = np.minimum(np.max(d, axis=1), 0)
        return np.abs(outside + inside)
    r, h = size
    dr = np.hypot(q[:, 0], q[:, 1]) - r
    dz = np.abs(q[:, 2]) - h / 2
    out = np.hypot(np.maximum(dr, 0), np.maximum(dz, 0))
    return np.abs(out + np.minimum(np.maximum(dr, dz), 0))


def cmd_lidar(args):
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    h = Harness([ROBOT])
    scans = []
    topic = f'/{NS}/sensors/lidar3d_0/points'
    h.create_subscription(PointCloud2, topic, lambda m: scans.append(m), 5)
    h.set_speed(0.0)
    h.set_incline(0.0)
    set_pose(ROBOT, 0.0, 0.0, 0.25)
    h.wait_sim(3.0)
    h.wait_for(lambda: len(scans) > 0, 60, 'lidar scan')
    scans.clear()
    h.wait_for(lambda: len(scans) >= args.scans, 60, 'scans')
    got = list(scans[:args.scans])                 # snapshot: the subscription keeps appending
    pose = h.gt.latest(ROBOT)
    print(f'robot pose x,y,z = {pose[1].round(3)}, frame_id of cloud: {got[0].header.frame_id}, '
          f'{got[0].width} x {got[0].height} points, fields '
          f'{[f.name for f in got[0].fields]}')

    p = load_params(os.path.join(get_package_share_directory('erdem_treadmill_description'),
                                 'config', 'treadmill.yaml'))
    geom = build_geometry(p)
    parts = [(x.name, np.array(x.center), rpy_to_rot(*x.rpy), x.shape,
              list(x.size) if x.shape == 'box' else list(x.size[:2]), True)
             for x in geom.parts if x.collision and x.link != 'belt']
    belt = [x for x in geom.parts if x.name == 'belt'][0]
    parts.append(('belt', np.array(belt.center), np.eye(3), 'box', list(belt.size), True))
    parts += [(n, c, R, s, z, False) for n, c, R, s, z in surface_parts_from_world()]
    parts.append(('floor', np.array([0, 0, -0.05]), np.eye(3), 'box', [8.2, 6.2, 0.1], False))

    # robot pose -> laser frame in world (laser axes parallel to base_link, 0.344 above it)
    Rr = quat_to_rot(pose[2])
    laser_w = pose[1] + Rr @ np.array([0.0, 0.0, args.laser_height])
    stats = {}
    tot_pts = 0
    ring_counts = []
    for m in got:
        arr = point_cloud2.read_points(m, field_names=('x', 'y', 'z', 'ring'), skip_nans=False)
        L = np.stack([np.asarray(arr[k], dtype=float) for k in ('x', 'y', 'z')], 1)
        ring = np.asarray(arr['ring'], dtype=int)
        rng = np.linalg.norm(L, axis=1)
        keep = np.isfinite(rng) & (rng > 0.05)
        L, ring, rng = L[keep], ring[keep], rng[keep]
        W = laser_w + L @ Rr.T
        best = np.full(len(W), 1e9)
        label = np.full(len(W), -1)
        for i, (n, c, R, shape, size, is_tm) in enumerate(parts):
            d = surface_distance(W, c, R, shape, size)
            better = d < best
            best[better] = d[better]
            label[better] = i
        label[best > args.tol] = -1                   # robot itself or unmatched
        tot_pts += len(W)
        ring_counts.append(len(np.unique(ring)))
        for i in np.unique(label):
            name = parts[i][0] if i >= 0 else 'unmatched (robot body / other)'
            sel = label == i
            st = stats.setdefault(name, {'n': [], 'rings': set(), 'rng': [], 'brg': [],
                                         'tm': parts[i][5] if i >= 0 else None})
            st['n'].append(int(sel.sum()))
            st['rings'].update(ring[sel].tolist())
            st['rng'].append(rng[sel])
            st['brg'].append(np.degrees(np.arctan2(L[sel, 1], L[sel, 0])))
    ns = len(got)
    print(f'{ns} scans, {tot_pts / ns:.0f} points/scan, rings present {int(np.mean(ring_counts))}')
    print(f'{"part":34s} {"pts/scan":>8s} {"rings":>5s} {"range min/mean/max [m]":>24s} '
          f'{"bearing min/mean/max [deg]":>28s}')
    treadmill_names = [x.name for x in geom.parts if x.collision] + ['belt']
    for name in sorted(stats, key=lambda k: -np.mean(stats[k]['n'])):
        st = stats[name]
        r, b = np.concatenate(st['rng']), np.concatenate(st['brg'])
        tag = '*' if st['tm'] else ' '
        print(f'{tag}{name:33s} {np.sum(st["n"]) / ns:8.1f} {len(st["rings"]):5d} '
              f'{r.min():8.3f}/{r.mean():6.3f}/{r.max():6.3f} '
              f'{b.min():10.1f}/{b.mean():7.1f}/{b.max():7.1f}')
    missed = [n for n in treadmill_names if n not in stats]
    print('* = treadmill part.  Treadmill parts with NO lidar hit:', ', '.join(missed) or 'none')
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('box')
    a.add_argument('--speeds', type=float, nargs='+', default=[0.3, 0.8])
    a.set_defaults(fn=cmd_box)
    a = sub.add_parser('incline')
    a.add_argument('--percent', type=float, default=6.0)
    a.add_argument('--settle', type=float, default=3.0)
    a.set_defaults(fn=cmd_incline)
    a = sub.add_parser('robot')
    a.add_argument('--speed', type=float, default=0.3)
    a.add_argument('--duration', type=float, default=8.0, help='hold test length [s]')
    a.add_argument('--drift-window', type=float, default=1.0, help='zero-cmd fit window [s]')
    a.set_defaults(fn=cmd_robot)
    a = sub.add_parser('lidar')
    a.add_argument('--scans', type=int, default=10)
    a.add_argument('--tol', type=float, default=0.03)
    a.add_argument('--laser-height', type=float, default=0.344)
    a.set_defaults(fn=cmd_lidar)
    args = ap.parse_args()
    rclpy.init()
    try:
        args.fn(args)
    finally:
        sys.stdout.flush()
        os._exit(0)      # the gz-transport thread aborts on normal interpreter teardown
