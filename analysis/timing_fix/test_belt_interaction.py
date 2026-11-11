"""Synthetic checks of the OAK-D belt-interaction script (pytest analysis/timing_fix; offline, no ROS, no bag)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import belt_interaction as bi  # noqa: E402


@pytest.mark.parametrize('seed', [0, 1, 2])
def test_no_coupling_is_none(seed):
    res = bi.analyse(*bi.synthetic(k=0.0, seed=seed))
    assert res['verdict'] == 'NONE'
    assert len(res['events']) == 4                  # the four x-step transients are found


@pytest.mark.parametrize('seed', [0, 1, 2])
def test_coupling_found_with_lag_and_gain(seed):
    res = bi.analyse(*bi.synthetic(k=0.02, lag=0.10, seed=seed))
    s = res['segments']['steady, events']
    assert res['verdict'] == 'INTERACTION'
    assert s['lag_s'] == pytest.approx(0.10, abs=0.04)          # belt follows the robot by 0.1 s
    assert s['gain'] == pytest.approx(0.02, rel=0.25)           # 20 mm/s per m/s^2


def test_belt_start_shows_belt_leading():
    # at the belt start the robot follows the belt: the belt leads (negative lag), which the script does not call interaction
    res = bi.analyse(*bi.synthetic(k=0.0))
    assert res['segments']['belt start']['lag_s'] < 0


def test_short_overlap_inconclusive():
    t_w, v_w, t_b, v_b = bi.synthetic(k=0.02)
    res = bi.analyse(t_w[:500], v_w[:500], t_b, v_b)
    assert res['verdict'] == 'INCONCLUSIVE'


def test_report_runs():
    txt = bi.report(bi.analyse(*bi.synthetic(k=0.02)), 'x')
    assert 'RESULT: INTERACTION' in txt and 'belt follows robot' in txt
