import numpy as np
import pytest

from erdem_treadmill_tools import sysid_profiles as P


@pytest.mark.parametrize('name', P.PROFILES)
def test_profiles_respect_hard_caps_and_end_at_zero(name):
    t, v, w = P.make(name)
    assert P.check_limits(v, w, P.HARD_MAX_V, P.HARD_MAX_W) == ''
    assert v[0] == 0 and w[0] == 0 and abs(v[-1]) < 1e-9 and abs(w[-1]) < 1e-9
    assert len(t) == len(v) == len(w)


def test_linear_steps_levels_and_return():
    t, v, w = P.make('linear_steps')
    assert set(np.round(np.unique(v), 3)) == {-0.5, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.5}
    m = P.expected_motion(t, v, w)
    assert m['net_m'] < 0.01 and m['max_distance_m'] == pytest.approx(1.0, abs=0.02)


def test_angular_steps_return_heading():
    t, v, w = P.make('angular_steps')
    m = P.expected_motion(t, v, w)
    assert abs(np.sum(w) / 50.0) < 1e-6 and m['yaw_max_deg'] < 60 and np.max(np.abs(w)) == pytest.approx(0.6)


def test_yaw_osc_amplitude():
    t, v, w = P.make('yaw_osc')
    yaw = np.degrees(np.cumsum(w) / 50.0)
    assert np.max(np.abs(yaw)) == pytest.approx(10.0, abs=0.5) and abs(yaw[-1]) < 0.5


def test_sweep_band():
    t, v, w = P.make('sine_sweep')
    assert np.max(v) <= 0.25 + 1e-9 and np.min(v) >= 0.0


def test_limits_refused_not_clipped():
    t, v, w = P.make('linear_steps')
    assert 'profile needs' in P.check_limits(v, w, 0.3, 0.8)
    assert 'hard caps' in P.check_limits(v, w, 0.6, 0.8)
    with pytest.raises(ValueError):
        P.make('spin')


def test_linear_steps_custom_speeds_for_the_floor_step_test():
    """Lab sheet floor step test: steps of 0.05 / 0.08 / 0.10 / 0.20 m/s, within the hard caps, net travel ~0."""
    from erdem_treadmill_tools import sysid_profiles as P
    t, v, w = P.make('linear_steps', speeds=(0.05, 0.08, 0.10, 0.20), hold=2.0)
    assert set(round(x, 3) for x in v) == {0.0, 0.05, -0.05, 0.08, -0.08, 0.1, -0.1, 0.2, -0.2}
    assert P.check_limits(v, w, P.HARD_MAX_V, P.HARD_MAX_W) == ''
    assert abs(sum(v) * (t[1] - t[0])) < 1e-6
