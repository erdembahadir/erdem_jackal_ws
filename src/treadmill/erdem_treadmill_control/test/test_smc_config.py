"""The SMC and ADRC plugins run under the same conditions as the PID (docs of treadmill_matlab: comparison_protocol.md, section 1):
its shared logic parameters (feed-forward low-pass, low-speed mode, re-entry rates) must have the same effective value as
pid.* in the sim config (control.yaml) and in the robot config (control.yaml + control_robot.yaml).  Effective value = the
C++ default of each plugin, overridden by the YAML layers."""
import os
import re

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SHARED = ['ff_filter_tau', 'v_min_sched', 'v_sched_hyst', 'reentry_rate_x', 'reentry_rate_w']


def cpp_defaults(path):
    src = open(os.path.join(PKG, 'src', path)).read()
    return {k: float(v) for k, v in re.findall(r'\{"(\w+)",\s*([-+0-9.eE]+)\}', src)}


def layer(files, ns):
    out = {}
    for f in files:
        y = yaml.safe_load(open(os.path.join(PKG, 'config', f)))
        out.update((y.get('controller_node', {}).get('ros__parameters', {}) or {}).get(ns, {}) or {})
    return out


def effective(files):
    pid = dict(cpp_defaults('controllers.cpp'), **layer(files, 'pid'))
    others = {n: dict(cpp_defaults(f'{n}_controller.cpp'), **layer(files, n)) for n in ('smc', 'adrc')}
    return pid, others


def test_shared_parameters_equal_sim_config():
    pid, others = effective(['control.yaml'])
    for n, c in others.items():
        for k in SHARED:
            assert c[k] == pid[k], f'control.yaml: {n}.{k} = {c[k]} but pid.{k} = {pid[k]}'


def test_shared_parameters_equal_robot_config():
    pid, others = effective(['control.yaml', 'control_robot.yaml'])
    for n, c in others.items():
        for k in SHARED:
            assert c[k] == pid[k], f'robot config: {n}.{k} = {c[k]} but pid.{k} = {pid[k]}'


def test_comparison_plugins_listed():
    y = yaml.safe_load(open(os.path.join(PKG, 'config', 'control.yaml')))
    for n in ('smc', 'adrc'):
        assert n in y['controller_node']['ros__parameters']['plugins']
