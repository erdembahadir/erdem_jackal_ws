from types import SimpleNamespace

from erdem_treadmill_tools.console_logic import capture_refusal, invalid_reason, parse_mode, status_line


def est(valid=True, lidar_age=0.0, x=0.031, y=0.001, yaw=0.0, vb=0.5):
    return SimpleNamespace(valid=valid, lidar_age=lidar_age, x=x, y=y, yaw=yaw, belt_speed=vb)


def test_invalid_reasons_in_order():
    assert 'no reference' in invalid_reason(None, None, 99)
    assert 'empty' in invalid_reason(0, None, 99)
    assert 'no estimate' in invalid_reason(2900, None, 99)
    assert 'no estimate' in invalid_reason(2900, est(), 5.0)
    r = invalid_reason(2900, est(valid=False, lidar_age=1.5), 0.1, 'icp_invalid,converged=0')
    assert '1.5 s' in r and 'icp_invalid' in r
    assert invalid_reason(2900, est(), 0.1) == ''


def test_capture_refused_while_belt_runs_or_robot_moves():
    assert capture_refusal(0.0, 0.0, 0.0, False) == ''
    assert 'belt is running' in capture_refusal(0.3, 0.3, 0.0, False)
    assert 'belt is running' in capture_refusal(0.0, 0.5, 0.0, False)    # target already set, belt about to move
    assert 'robot is moving' in capture_refusal(0.0, 0.0, -0.1, False)
    assert 'engaged' in capture_refusal(0.0, 0.0, 0.0, True)
    assert 'state' in capture_refusal(None, 0.0, 0.0, False)
    assert 'odometry' in capture_refusal(0.0, 0.0, None, False)


def test_parse_mode():
    assert parse_mode('engaged') == (True, '')
    assert parse_mode('disengaged,teleop') == (False, 'teleop')
    assert parse_mode('disengaged,engage refused: outside the safe zone: x error') == (
        False, 'engage refused: outside the safe zone: x error')


def test_status_line():
    s = status_line('engaged', est(), '', (0.03, 0, 0), 'normal', '')
    assert s.startswith('ENGAGED') and 'est OK' in s and 'sup normal' in s and 'vb 0.50' in s
    s = status_line('disengaged', None, 'no reference captured: press r', (0.03, 0, 0), '', 'engage refused: x', 130)
    assert 'est INVALID' in s and 'engage refused' in s and len(s) <= 129
