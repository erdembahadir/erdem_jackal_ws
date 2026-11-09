"""Every test of this package refuses to run outside the sim environment (erdem_treadmill_tools.sim_env, the sim_mode alias):
no robot zenoh configuration, ROS_DOMAIN_ID 42, localhost discovery.  Tests switch to their own domain afterwards."""
from erdem_treadmill_tools.sim_env import require_sim_env

require_sim_env(__package__ or "these tests")
