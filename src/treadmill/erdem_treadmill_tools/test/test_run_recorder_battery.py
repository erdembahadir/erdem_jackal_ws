"""The lab recorder records the platform battery (the lab battery rule and quicklook's voltage column use it).  Recording only:
the estimator / controller guard (erdem_treadmill_estimator/test/test_no_belt_inputs.py) forbids it as an input."""
import os

from erdem_treadmill_tools.run_recorder import topics


def test_battery_topic_recorded():
    assert '/j100_0948/platform/bms/state' in topics('j100_0948')
    assert '/j100_0948/platform/bms/state' in topics('j100_0948', profile='levelling')


def test_guard_forbids_battery_as_input():
    here = os.path.dirname(os.path.abspath(__file__))
    text = open(os.path.join(here, '..', '..', 'erdem_treadmill_estimator', 'test', 'test_no_belt_inputs.py')).read()
    assert "r'bms/state'" in text and 'BatteryState' in text
