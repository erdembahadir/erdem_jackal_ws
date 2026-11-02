"""Constants shared by the sim validation scripts in this folder."""
import os

from ament_index_python.packages import get_package_share_directory
from erdem_treadmill_description.treadmill_model import load_params

# [m/s] read as treadmill_interface reads it: it rejects a non-zero command below this
SIM_BELT_MIN = load_params(os.path.join(get_package_share_directory('erdem_treadmill_description'), 'config', 'treadmill.yaml'))['speed']['min']

G2_BELT = SIM_BELT_MIN + 0.02      # [m/s] the lowest belt speed the checks run at, clear of the threshold
BELT_REACHED_TOL = 0.005           # [m/s] commanded vs /treadmill/state
