"""Self-checks of the timing test on synthetic data with known delays (pytest analysis/timing_fix)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import synth  # noqa: E402
import timing_core as tc  # noqa: E402
from timing_offset_test import analyse, criteria  # noqa: E402


def test_lag_sign_and_value():
    t = np.arange(0, 60, 0.01)
    rng = np.random.default_rng(0)
    x = np.convolve(rng.normal(size=len(t)), np.ones(30) / 30, 'same')
    y = np.interp(t - 0.123, t, x)                 # y is x delayed by 0.123 s
    L, c = tc.lag(t, x, t, y, 1, 59)
    assert L == pytest.approx(0.123, abs=0.003) and c > 0.99


def test_phase_delay_pure_delay():
    t = np.arange(0, 120, 0.01)
    rng = np.random.default_rng(1)
    x = np.convolve(rng.normal(size=len(t)), np.ones(20) / 20, 'same')
    y = np.interp(t - 0.08, t, x)
    for f, coh, d in tc.phase_delay(t, x, t, y, 1, 119):
        assert coh > 0.9 and d == pytest.approx(0.08, abs=0.01), f


@pytest.mark.parametrize('err', [0.0, 0.14])
def test_synthetic_run(err):
    res = analyse(synth.make_run(lidar_stamp_error=err))
    L = res['lags']
    assert L['wheel->lidar_point']['lag'] == pytest.approx(-err, abs=0.015)
    assert L['wheel->imu']['lag'] == pytest.approx(0.015, abs=0.01)
    # header stamp = scan start: the EKF offset is the stamp error plus ~half a scan
    assert res['lidar_time_offset_floor'] == pytest.approx(err + 0.05, abs=0.02)
    crit = criteria(res)
    assert crit['Q'][0] and crit['C'][0]
    assert crit['GATE'][0] == (err == 0.0)


def test_windows_merge():
    t = np.arange(0, 30, 0.02)
    v = np.where((t > 5) & (t < 9), 0.1, 0.0) + np.where((t > 20) & (t < 22), -0.1, 0.0)
    w = tc.motion_windows(t, v)
    assert len(w) == 2 and w[0][0] == pytest.approx(4.0, abs=0.05)


def test_source_fix_gate_campaign():
    # Nov 2026 campaign gate: closed for correct stamps and for an offset the lidar source cannot fix (lidar not before the command)
    from timing_offset_test import source_fix_gate
    for err in (0.0, 0.14):
        res = analyse(synth.make_run(lidar_stamp_error=err))
        ok, txt = source_fix_gate(res, criteria(res))
        assert not ok and txt.startswith('CLOSED')
    # open (pending lab confirmation) only for a clear, frequency-independent lidar line ahead of the command
    res = {'lags': {'cmd->wheel': {'lag': 0.15}, 'cmd->lidar_point': {'lag': -0.05}}}
    crit = {'Q': (True, ''), 'pure_delay (info)': (True, '')}
    ok, txt = source_fix_gate(res, crit)
    assert ok and 'lab confirms' in txt
    crit['pure_delay (info)'] = (False, '')          # frequency-dependent: closed
    assert not source_fix_gate(res, crit)[0]
    del crit['pure_delay (info)']                    # not shown: closed
    assert not source_fix_gate(res, crit)[0]
