"""Parameter profiles (config/profiles/, control_robot.launch.py profile:=tuned|baseline): the tuned gains are the
treadmill_matlab design (design/pid_tuning_amax), the baseline is the robot as it ran until 9 Nov, both profiles keep the
shared plugin logic equal (as test_smc_config) and the controller and supervisor normal limits consistent."""
import os
import re

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
CFG = os.path.join(PKG, 'config')
SHARED = ['ff_filter_tau', 'v_min_sched', 'v_sched_hyst', 'reentry_rate_x', 'reentry_rate_w']
TUNED = {'pid': {'kp_x': 2.5824, 'ki_x': 2.5824, 'kd_x': 0.1826, 'd_mode': 1.0, 'd_N': 3.0, 'wn': 1.0, 'zeta': 0.8},
         'smc': {'lam_x': 1.8166, 'q_x': 0.2109, 'phi_x': 0.3793},
         'adrc': {'wc_x': 0.04426, 'wo_x': 2.1244}}
BASELINE = {'pid': {'kp_x': 1.8, 'ki_x': 1.0, 'kd_x': 0.0, 'wn': 1.0, 'zeta': 0.8}}


def files(profile):
    return ['control.yaml', 'control_robot.yaml', os.path.join('profiles', f'{profile}.yaml')]


def node(profile, name):
    out = {}
    for f in files(profile):
        y = (yaml.safe_load(open(os.path.join(CFG, f))) or {}).get(name, {}).get('ros__parameters', {}) or {}
        for k, v in y.items():
            if isinstance(v, dict):
                out.setdefault(k, {}).update(v)
            else:
                out[k] = v
    return out


def cpp_defaults(path):
    src = open(os.path.join(PKG, 'src', path)).read()
    return {k: float(v) for k, v in re.findall(r'\{"(\w+)",\s*([-+0-9.eE]+)\}', src)}


@pytest.mark.parametrize('profile', ['tuned', 'baseline'])
def test_shared_logic_equal(profile):
    c = node(profile, 'controller_node')
    pid = dict(cpp_defaults('controllers.cpp'), **c.get('pid', {}))
    for n in ('smc', 'adrc'):
        o = dict(cpp_defaults(f'{n}_controller.cpp'), **c.get(n, {}))
        for k in SHARED:
            assert o[k] == pid[k], f'{profile}: {n}.{k} = {o[k]} but pid.{k} = {pid[k]}'


@pytest.mark.parametrize('profile', ['tuned', 'baseline'])
def test_controller_and_supervisor_limits_agree(profile):
    c, s = node(profile, 'controller_node')['limits'], node(profile, 'safety_supervisor')['limits']
    for k in ('v_min', 'v_max', 'w_max'):
        assert c[k] == s[k], f'{profile}: controller limits.{k} {c[k]} != supervisor {s[k]}'


def test_tuned_values():
    c = node('tuned', 'controller_node')
    for plug, kv in TUNED.items():
        for k, v in kv.items():
            assert c[plug][k] == v, f'tuned {plug}.{k} = {c[plug][k]}, design {v}'
    assert c['limits']['v_max'] == 1.0
    assert node('tuned', 'safety_supervisor')['limits']['a_max'] == 1.9


def test_baseline_is_the_old_robot():
    c, s = node('baseline', 'controller_node'), node('baseline', 'safety_supervisor')
    for k, v in BASELINE['pid'].items():
        assert c['pid'][k] == v
    assert c.get('pid', {}).get('d_mode', 0.0) == 0.0
    assert c['limits']['v_max'] == 0.7 and s['limits']['v_max'] == 0.7 and s['limits']['a_max'] == 0.5


def test_launch_offers_both_profiles():
    src = open(os.path.join(PKG, 'launch', 'control_robot.launch.py')).read()
    assert "DeclareLaunchArgument('profile', default_value='tuned', choices=['tuned', 'baseline']" in src
    assert "'profiles', arg('profile') + '.yaml'" in src
