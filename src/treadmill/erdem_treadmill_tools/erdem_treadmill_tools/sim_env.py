"""The sim environment guard: every test and sim script refuses to run unless the shell is in the isolated sim environment,
the one the `sim_mode` alias sets (~/.bashrc):

    unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=42

Refused: ROS_DOMAIN_ID other than 42, discovery range other than LOCALHOST, any robot zenoh configuration
(RMW_IMPLEMENTATION rmw_zenoh_cpp, ZENOH_CONFIG_OVERRIDE / ZENOH_ROUTER_CONFIG_URI / ZENOH_SESSION_CONFIG_URI set). Tests
may switch to their own random domain afterwards (in-process); the check is on the shell they were started from.
"""
import os
import sys

SIM_DOMAIN = '42'
ZENOH_VARS = ('ZENOH_CONFIG_OVERRIDE', 'ZENOH_ROUTER_CONFIG_URI', 'ZENOH_SESSION_CONFIG_URI')


def sim_env_problems(env=None):
    """List of reasons why env (default os.environ) is not the sim environment; empty = ok."""
    e = os.environ if env is None else env
    bad = []
    if e.get('ROS_DOMAIN_ID') != SIM_DOMAIN:
        bad.append(f'ROS_DOMAIN_ID is {e.get("ROS_DOMAIN_ID")!r}, not {SIM_DOMAIN}')
    if e.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        bad.append(f'ROS_AUTOMATIC_DISCOVERY_RANGE is {e.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!r}, not LOCALHOST')
    if 'zenoh' in e.get('RMW_IMPLEMENTATION', ''):
        bad.append(f'RMW_IMPLEMENTATION is {e.get("RMW_IMPLEMENTATION")} (robot setup)')
    for v in ZENOH_VARS:
        if e.get(v):
            bad.append(f'{v} is set (robot zenoh configuration)')
    return bad


def require_sim_env(what='this script'):
    """Exit (SystemExit) with the reasons unless the environment is the sim environment."""
    bad = sim_env_problems()
    if bad:
        sys.exit(f'{what} refuses to run outside the sim environment (run `sim_mode` first; never against the robot): '
                 + '; '.join(bad))
