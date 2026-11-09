"""The sim environment guard (erdem_treadmill_tools.sim_env): its logic, and that every test folder and sim script uses it."""
import os
import re

import pytest

from erdem_treadmill_tools.sim_env import sim_env_problems

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
SIM = {'ROS_DOMAIN_ID': '42', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
SCRIPTS = ['analysis/comparison_gz/run_protocol_gz.py', 'analysis/comparison_gz/runaway_gz.py',
           'analysis/robot_bringup/validate_estop.py', 'analysis/robot_bringup/validate_robot_launch.py',
           'analysis/robot_bringup/viz_check.py', 'analysis/baseline_v1/run_matrix.py', 'analysis/baseline_v1/managed_matrix.py',
           'analysis/baseline_v1/sim_session.py', 'analysis/estimator_eval/record_sim_bags.py',
           'src/treadmill/erdem_treadmill_sim/erdem_treadmill_sim/eval_stage2.py',
           'src/treadmill/erdem_treadmill_sim/erdem_treadmill_sim/eval_stage3.py',
           'src/treadmill/erdem_treadmill_sim/launch/sim.launch.py']


def test_sim_env_accepted():
    assert sim_env_problems(SIM) == []


@pytest.mark.parametrize('change', [
    {'RMW_IMPLEMENTATION': 'rmw_zenoh_cpp'},
    {'ZENOH_CONFIG_OVERRIDE': 'mode="client";connect/endpoints=["tcp/192.168.131.1:7447"]'},
    {'ROS_DOMAIN_ID': '0'}, {'ROS_DOMAIN_ID': None},
    {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}, {'ROS_AUTOMATIC_DISCOVERY_RANGE': None},
])
def test_robot_like_env_refused(change):
    env = dict(SIM)
    for k, v in change.items():
        if v is None:
            env.pop(k, None)
        else:
            env[k] = v
    assert sim_env_problems(env), change


def test_the_robot_shell_of_this_pc_is_refused():
    """~/.bashrc of this PC (robot setup): domain default, zenoh client to the robot."""
    env = {'RMW_IMPLEMENTATION': 'rmw_zenoh_cpp', 'ZENOH_CONFIG_OVERRIDE': 'mode="client";connect/endpoints=["tcp/192.168.131.1:7447"]',
           'ROS_DOMAIN_ID': '0', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}
    assert len(sim_env_problems(env)) == 4


@pytest.mark.parametrize('pkg', ['control', 'estimator', 'ftms', 'sim', 'tools'])
def test_every_test_folder_has_the_guard(pkg):
    src = open(os.path.join(WS, 'src', 'treadmill', f'erdem_treadmill_{pkg}', 'test', 'conftest.py')).read()
    assert 'require_sim_env(' in src


@pytest.mark.parametrize('path', SCRIPTS)
def test_every_sim_script_has_the_guard(path):
    src = open(os.path.join(WS, path)).read()
    assert re.search(r'require_sim_env\(|sim_env_problems\(', src), path
