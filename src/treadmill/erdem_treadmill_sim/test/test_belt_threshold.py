"""Belt start threshold: the minimum comes from speed.min_kmh of treadmill.yaml, as treadmill_interface reads it (no ROS spin)."""
import os

from ament_index_python.packages import get_package_share_directory
from erdem_treadmill_description.treadmill_model import load_params

from erdem_treadmill_sim.belt_limits import below_minimum, min_speed_ms


def yaml_min_kmh():
    path = os.path.join(get_package_share_directory('erdem_treadmill_description'), 'config', 'treadmill.yaml')
    return load_params(path)['speed']['min_kmh']


def test_value_read_from_yaml():
    assert yaml_min_kmh() == 1.0
    assert min_speed_ms(yaml_min_kmh()) == 1 / 3.6


def test_below_the_minimum_rejected():
    assert below_minimum(0.27, min_speed_ms(yaml_min_kmh()))


def test_at_and_above_the_minimum_accepted():
    v_min = min_speed_ms(yaml_min_kmh())
    for v in (1 / 3.6, 0.278, 0.30):
        assert not below_minimum(v, v_min), v
