"""The raised normal-operation limits (profile 'tuned': v 1.0 m/s, a 1.9 m/s^2) must not change the supervisor's fault
behaviour (decision 9 Nov: fault ramp / fault_walk limits stay as they are).

Static: the effective fault parameters (control.yaml + control_robot.yaml + profile) are the same in both profiles and equal
the values the robot ran with before the profiles (fault acceleration 0.5 m/s^2, fault speed limit 0.7 m/s, ramp 0.5 m/s^2,
walk 1.5 s, fault_mode walk).
Runtime: the real safety_supervisor with the tuned profile's files: a command step in normal operation rises at 1.9 m/s^2
up to the new 1.0 m/s range; the same step in fault_track rises at 0.5 m/s^2 and is clamped at 0.7 m/s."""
import os
import random
import subprocess
import time

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory

from test_supervisor_fault_walk import out_after, play
from test_supervisor_latency import EXE, Harness

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(os.path.dirname(HERE), 'config')
OLD = {'fault_mode': 'walk', 'fault_walk_time': 1.5, 'fault_ramp_decel': 0.5, 'heading_kp': 1.0, 'hold_time': 0.5,
       'fault_a': 0.5, 'fault_v': 0.7}
FAULT_KEYS = ('fault_mode', 'fault_walk_time', 'fault_ramp_decel', 'heading_kp', 'hold_time', 'watchdog', 'belt_stop_speed',
              'belt_stop_time')


def layers(profile):
    return [os.path.join(CFG, 'control.yaml'), os.path.join(CFG, 'control_robot.yaml'),
            os.path.join(CFG, 'profiles', f'{profile}.yaml')]


def flat(d, pre=''):
    out = {}
    for k, v in (d or {}).items():
        if isinstance(v, dict):
            out.update(flat(v, f'{pre}{k}.'))
        else:
            out[pre + k] = v
    return out


def supervisor(profile):
    p = {}
    for f in layers(profile):
        p.update(flat((yaml.safe_load(open(f)) or {}).get('safety_supervisor', {}).get('ros__parameters', {})))
    return p


def effective_fault(p):
    fa = p.get('limits.fault_a_max', -1.0)
    fv = p.get('limits.fault_v_max', -1.0)
    return {**{k: p.get(k) for k in FAULT_KEYS},
            'fault_a': fa if fa >= 0 else p['limits.a_max'],
            'fault_v': min(fv, p['limits.v_max']) if fv >= 0 else p['limits.v_max']}


def test_fault_parameters_equal_in_both_profiles():
    assert effective_fault(supervisor('baseline')) == effective_fault(supervisor('tuned'))


@pytest.mark.parametrize('profile', ['baseline', 'tuned'])
def test_fault_parameters_equal_the_old_robot_values(profile):
    e = effective_fault(supervisor(profile))
    for k, v in OLD.items():
        assert e[k] == v, f'{profile}: {k} = {e[k]}, was {v}'


def test_profiles_do_not_set_fault_keys():
    """The profiles change gains and normal-operation limits only."""
    for prof in ('baseline', 'tuned'):
        y = yaml.safe_load(open(os.path.join(CFG, 'profiles', f'{prof}.yaml')))
        keys = flat(y.get('safety_supervisor', {}).get('ros__parameters', {}))
        bad = [k for k in keys if k.split('.')[-1] in FAULT_KEYS or k == 'fault_mode']
        assert not bad, f'{prof}.yaml sets fault parameters {bad}'


def test_tuned_normal_limits():
    p = supervisor('tuned')
    assert p['limits.v_max'] == 1.0 and p['limits.a_max'] == 1.9
    assert p['limits.a_max'] < 2.0, 'must stay below the platform limit (diff_4wd.yaml linear.x.max_acceleration 2.0)'


@pytest.fixture()
def h():
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
    rclpy.init()
    hh = Harness()
    args = [EXE, '--ros-args']
    for f in layers('tuned'):
        args += ['--params-file', f]
    args += ['-p', 'use_sim_time:=true', '-p', 'robot_ns:=j100_0000', '-p', 'teleop_topics:=[/j100_0000/joy_teleop/cmd_vel]',
             '-p', 'imu_topic:=/j100_0000/sensors/imu_0/data']
    p = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.5)
    hh.set_clock(100.0)
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import TwistStamped
    hh.imu = hh.node.create_publisher(Imu, '/j100_0000/sensors/imu_0/data', 10)
    hh.teleop = hh.node.create_publisher(TwistStamped, '/j100_0000/joy_teleop/cmd_vel', 10)
    play(hh, 1.0)
    yield hh
    p.terminate()
    p.wait(timeout=5)
    hh.node.destroy_node()
    rclpy.shutdown()


def rate_and_top(o, t_from, v_lo=0.35, v_hi=0.65):
    r = [(t, v) for t, v, _ in o if t >= t_from and v_lo < v < v_hi]
    rate = (r[-1][1] - r[0][1]) / (r[-1][0] - r[0][0]) if len(r) > 1 else float('nan')
    return rate, max(v for t, v, _ in o if t >= t_from)


def test_normal_operation_uses_the_raised_limits(h):
    n0 = len(h.out)
    t0 = h.t
    play(h, 1.0, cmd=0.95)
    rate, top = rate_and_top(out_after(h, n0), t0)
    assert abs(rate - 1.9) < 0.15, rate
    assert abs(top - 0.95) < 1e-6, top


def test_fault_track_keeps_the_old_limits(h):
    e0 = len(h.events)
    play(h, 0.2, y=0.045)                                     # lateral limit -> fault_track (estimate valid)
    assert 'fault_track,lateral_limit' in h.events[e0:], h.events[e0:]
    n0 = len(h.out)
    t0 = h.t
    play(h, 2.0, y=0.045, cmd=0.95)
    rate, top = rate_and_top(out_after(h, n0), t0)
    assert abs(rate - 0.5) < 0.05, rate
    assert abs(top - 0.7) < 1e-6, top
