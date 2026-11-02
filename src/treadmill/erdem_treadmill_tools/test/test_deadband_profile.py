import numpy as np
import pytest

from erdem_treadmill_tools import deadband_profile as P


def test_hard_cap():
    assert P.HARD_CAP == 0.02
    with pytest.raises(ValueError):
        P.make(peak=0.021)
    with pytest.raises(ValueError):
        P.make(peak=-0.01)
    assert P.make(peak=0.02)[1].max() == 0.02
    assert P.capped(0.5) == 0.02 and P.capped(-0.5) == -0.02 and P.capped(0.015) == 0.015


def test_default_profile_shape():
    t, v = P.make()
    assert v.max() == 0.015 and v.min() == -0.015
    assert v[0] == 0.0 and abs(v[-1]) < 1e-12
    assert t[-1] == pytest.approx(2 * (60 + 5 + 60 + 5), abs=0.1)
    assert np.all(np.abs(np.diff(v)) < 2e-5 + 0.015 / (60 * 50))       # slow everywhere, no step between the segments


def test_travel_and_return():
    t, v = P.make()
    assert P.max_travel(t, v) == pytest.approx(0.015 * (60 + 5), abs=0.002)     # ~1 m: does not fit on the belt
    assert abs(np.sum(v) * (t[1] - t[0])) < 1e-6                                # back at the start
    t, v = P.make(ramp_time=8.0, hold=1.0, rest=1.0)
    assert P.max_travel(t, v) < 0.2


def test_travel_guard():
    g = P.TravelGuard(0.1)
    assert not g.update(0.0, 0.05)
    assert not g.update(1.0, 0.05)
    assert g.update(3.0, 0.05) and g.x == pytest.approx(0.15)
    g = P.TravelGuard(0.1)
    g.update(0.0, -0.05)
    assert g.update(3.0, -0.05)


def test_other_publishers():
    assert P.other_publishers(['cmd_vel_bridge']) == []
    assert P.other_publishers(['safety_supervisor', 'cmd_vel_bridge']) == ['safety_supervisor']
