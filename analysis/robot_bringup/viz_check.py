#!/usr/bin/env python3
"""Sim check of the RViz relay (docs/BRINGUP.md): sim + estimator + control_robot.launch.py (robot namespace switched), engaged at
G2_BELT (sim_constants.py; exits if the sim belt does not reach the commanded speed).  Measures (1) the estimator latency (/treadmill/lidar_pose latency_ms) with the relay off, then with the relay and a
PC-side subscriber to everything RViz subscribes to; (2) the bandwidth / rate / size of /treadmill/viz/*; (3) that the relay
publishes nothing on a robot TF topic.  sim_mode only.
  python3 analysis/robot_bringup/viz_check.py [--seconds 30] [--belt 0 for the belt-stopped comparison]
"""
import argparse, os, signal, subprocess, sys, time
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64
from std_srvs.srv import SetBool
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
from rclpy.serialization import serialize_message
from erdem_treadmill_msgs.msg import LidarPose, TreadmillEstimate, TreadmillState
from sim_constants import BELT_REACHED_TOL, G2_BELT

from erdem_treadmill_tools.sim_env import require_sim_env  # noqa: E402

require_sim_env('viz_check.py')   # never against the robot: sim_mode environment only

ap = argparse.ArgumentParser(); ap.add_argument('--seconds', type=float, default=30.0); ap.add_argument('--belt', type=float, default=G2_BELT); a = ap.parse_args()
if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp' or os.environ.get('ROS_DOMAIN_ID') != '42':
    sys.exit('sim_mode only')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results'); os.makedirs(OUT, exist_ok=True)
def start(cmd, log):
    return subprocess.Popen(cmd, stdout=open(os.path.join(OUT, log), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try: p.wait(timeout=20)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
def preview(last):
    """Top view of what RViz shows (cloud transformed by the viz TF, markers) -> results/viz_preview.png."""
    import math
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from visualization_msgs.msg import Marker
    tf = last['/treadmill/viz/tf'].transforms[0].transform
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    c = last['/treadmill/viz/cloud']; pts = np.frombuffer(bytes(c.data), dtype=np.float32).reshape(-1, 3)
    X = tf.translation.x + math.cos(yaw) * pts[:, 0] - math.sin(yaw) * pts[:, 1]; Y = tf.translation.y + math.sin(yaw) * pts[:, 0] + math.cos(yaw) * pts[:, 1]
    fig, ax = plt.subplots(figsize=(10, 7)); sc = ax.scatter(X, Y, c=pts[:, 2], s=3, cmap='viridis'); fig.colorbar(sc, label='z [m]')
    for m in last['/treadmill/viz/markers'].markers:
        rgb = (m.color.r, m.color.g * 0.8, m.color.b)
        if m.type == Marker.LINE_STRIP:
            px = np.array([p.x for p in m.points]); py = np.array([p.y for p in m.points])
            if m.header.frame_id == 'viz/base_link':
                px, py = tf.translation.x + math.cos(yaw) * px - math.sin(yaw) * py, tf.translation.y + math.sin(yaw) * px + math.cos(yaw) * py
            ax.plot(px, py, color=rgb, lw=1.5)
        elif m.type == Marker.CUBE:
            ax.add_patch(plt.Rectangle((m.pose.position.x - m.scale.x / 2, m.pose.position.y - m.scale.y / 2), m.scale.x, m.scale.y, color=rgb, alpha=0.3))
        elif m.type == Marker.TEXT_VIEW_FACING:
            ax.text(m.pose.position.x, -0.9, m.text, fontsize=8, family='monospace')
    ax.set_aspect('equal'); ax.set_xlim(-1.8, 2.6); ax.set_ylim(-1.3, 1.3); ax.set_xlabel('x viz/treadmill [m]'); ax.set_ylabel('y [m]')
    ax.set_title(f'viz relay content (sim, top view): {len(pts)} points, {len(last["/treadmill/viz/markers"].markers)} markers')
    fig.tight_layout(); fig.savefig(os.path.join(OUT, 'viz_preview.png'), dpi=100)


procs = []
try:
    procs.append(start(['ros2', 'launch', 'erdem_treadmill_sim', 'sim.launch.py', 'gui:=false', 'rviz:=false', 'estimator:=true', 'x:=0.03'], 'viz_sim.log'))
    rclpy.init()
    n = rclpy.create_node('viz_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    st = {'est': None, 'lat': [], 'belt': None}
    n.create_subscription(TreadmillState, '/treadmill/state', lambda m: st.__setitem__('belt', m.speed), 10)
    n.create_subscription(TreadmillEstimate, '/treadmill/estimate', lambda m: st.__setitem__('est', m), 10)
    n.create_subscription(LidarPose, '/treadmill/lidar_pose', lambda m: st['lat'].append(m.latency_ms), 50)
    # the sim has no platform e-stop publisher: released, 1 Hz best effort as the robot (engage needs its state)
    estop = n.create_publisher(Bool, '/j100_0000/platform/emergency_stop', qos_profile_sensor_data)
    estop_t = [0.0]
    def spin(s):
        end = time.time() + s
        while time.time() < end:
            if time.time() - estop_t[0] >= 1.0:
                estop.publish(Bool(data=False))
                estop_t[0] = time.time()
            rclpy.spin_once(n, timeout_sec=0.02)
    sim_now = lambda: n.get_clock().now().nanoseconds * 1e-9
    end = time.time() + 120
    while time.time() < end and not (st['est'] and st['est'].valid): spin(0.5)
    if not (st['est'] and st['est'].valid): sys.exit('no valid estimate')
    procs.append(start(['ros2', 'launch', 'erdem_treadmill_control', 'control_robot.launch.py', 'robot_ns:=j100_0000', 'use_sim_time:=true',
                        'estop_request_topic:=/sim_validation/estop_request'], 'viz_control.log'))
    spin(5.0)
    eng = n.create_client(SetBool, '/treadmill/controller/engage'); eng.wait_for_service(timeout_sec=10)
    f = eng.call_async(SetBool.Request(data=True)); [spin(0.1) for _ in range(30) if not f.done()]
    belt = n.create_publisher(Float64, '/treadmill/cmd_speed', 10)
    for _ in range(3): belt.publish(Float64(data=a.belt)); spin(0.1)
    spin(8.0)
    if st['belt'] is None or abs(st['belt'] - a.belt) > BELT_REACHED_TOL: sys.exit(f'belt did not reach {a.belt:.3f} m/s (sim state {st["belt"]})')
    print(f'belt commanded {a.belt:.3f} m/s, sim state {st["belt"]:.3f} m/s')
    st['lat'] = []; spin(a.seconds); lat_off = np.array(st['lat'])
    # relay on (same as estimator_robot.launch.py viz:=true) + the PC subscriber (what RViz subscribes to)
    procs.append(start(['ros2', 'run', 'erdem_treadmill_tools', 'viz_relay', '--ros-args', '-p', 'robot_ns:=j100_0000', '-p', 'use_sim_time:=true'], 'viz_relay.log'))
    bw, last = {}, {}
    def counter(topic):
        def cb(m):
            b = bw.setdefault(topic, {'n': 0, 'bytes': 0, 'pts': []})
            b['n'] += 1; b['bytes'] += len(serialize_message(m))
            if isinstance(m, PointCloud2): b['pts'].append(m.width * m.height)
            last[topic] = m
        return cb
    for topic, typ in (('/treadmill/viz/cloud', PointCloud2), ('/treadmill/viz/markers', MarkerArray), ('/treadmill/viz/tf', TFMessage)):
        n.create_subscription(typ, topic, counter(topic), 10)
    spin(5.0)
    for b in bw.values(): b.update(n=0, bytes=0, pts=[])
    viz_pubs = [t for t, _ in n.get_publisher_names_and_types_by_node('viz_relay', '/')]
    st['lat'] = []; t0 = time.time(); s0 = sim_now(); spin(a.seconds); dt = time.time() - t0; dts = sim_now() - s0; lat_on = np.array(st['lat'])
    preview(last)
    stop(procs.pop())                                            # relay off again: drift of the sim load vs the relay's effect
    spin(3.0); st['lat'] = []; spin(a.seconds); lat_off2 = np.array(st['lat'])
    total = 0
    print(f'PC subscriber over {dt:.0f} s wall = {dts:.1f} s sim time (real time factor {dts / dt:.2f}); rates in sim time = robot rates:')
    for topic, b in sorted(bw.items()):
        total += b['bytes'] / dts
        extra = f', {np.mean(b["pts"]):.0f} points (min {min(b["pts"])}, max {max(b["pts"])})' if b['pts'] else ''
        print(f'  {topic:26s} {b["n"] / dts:5.2f} Hz  {b["bytes"] / max(b["n"], 1) / 1024:7.1f} kB/msg  {b["bytes"] / dts / 1024:7.1f} kB/s{extra}')
    print(f'  total {total / 1024:.1f} kB/s = {total / 1e6:.3f} MB/s (target < 0.5 MB/s)')
    for name, l in (('relay off', lat_off), ('relay + subscriber on', lat_on), ('relay off again', lat_off2)):
        print(f'estimator latency {name:22s}: mean {l.mean():.1f} p95 {np.percentile(l, 95):.1f} max {l.max():.1f} ms (n {len(l)})')
    pubs = viz_pubs
    print('viz_relay publishes:', pubs)
    print('robot TF untouched:', not any(t in ('/tf', '/tf_static') or t.endswith('/tf') and not t.startswith('/treadmill/viz') for t in pubs))
finally:
    for p in reversed(procs): stop(p)
    subprocess.run(['ros2', 'run', 'erdem_treadmill_sim', 'sim_kill'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
