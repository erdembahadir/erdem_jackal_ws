from types import SimpleNamespace

from erdem_treadmill_tools.console_logic import (alarm_text, capture_refusal, capture_warning, estop_reset_refusal, estop_text, invalid_reason,
                                                 no_motion_text, NoMotionFlag, parse_mode, push_wrench, status_line)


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
    assert capture_refusal(0.0, False) == ''
    assert 'robot is moving' in capture_refusal(-0.1, False)
    assert 'engaged' in capture_refusal(0.0, True)
    assert 'odometry' in capture_refusal(None, False)


def test_ftms_setpoint_is_only_a_warning():
    """28 Oct: r was refused with 'belt is running (0.28 m/s, target 0.28)' on a stopped belt (FTMS = console setpoint)."""
    assert 'setpoint' in capture_warning(0.28)
    assert capture_warning(0.0) == '' and capture_warning(None) == ''


def test_parse_mode():
    assert parse_mode('engaged') == (True, '')
    assert parse_mode('disengaged,teleop') == (False, 'teleop')
    assert parse_mode('disengaged,engage refused: outside the safe zone: x error') == (
        False, 'engage refused: outside the safe zone: x error')


def test_status_line():
    s = status_line('engaged', est(), '', (0.03, 0, 0), 'normal', '')
    assert s.startswith('ENGAGED') and 'est OK' in s and 'sup normal' in s and 'vb 0.50' in s and 'y +1.0mm' in s
    s = status_line('engaged', est(), '', (0.03, 0, 0), 'normal', '', peaks=(8.25, 1.04))
    assert 'peak y 8.2mm yaw 1.0deg' in s or 'peak y 8.3mm yaw 1.0deg' in s
    s = status_line('disengaged', None, 'no reference captured: press r', (0.03, 0, 0), '', 'engage refused: x', 130)
    assert 'est INVALID' in s and 'engage refused' in s and len(s) <= 129


def test_push_wrench():
    text, fx, fy, tz = push_wrench('j')
    assert (fx, fy, tz) == (0.0, 120.0, 0.0) and '+y' in text and '120 N' in text
    assert push_wrench('l')[1:] == (0.0, -120.0, 0.0)
    assert push_wrench('k')[1:] == (-120.0, 0.0, 0.0)
    text, fx, fy, tz = push_wrench('o')
    assert (fx, fy) == (0.0, 0.0) and tz < 0 and 'yaw' in text


def test_alarm_on_every_fault():
    for sup in ('fault_track', 'fault_walk', 'fault_ramp', 'fault_stopped', 'fault_teleop', 'estop'):
        assert 'PULL THE SAFETY KEY' in alarm_text(sup), sup
        assert status_line('engaged', est(), '', (0.03, 0, 0), sup, '').startswith('!!! PULL THE SAFETY KEY !!!')
    for sup in ('normal', 'hold', 'monitor', ''):
        assert alarm_text(sup) == '', sup


def test_estop_reset_refused_while_walking_on_a_running_belt():
    assert 'safety key' in estop_reset_refusal('fault_walk', 0.3)
    assert 'safety key' in estop_reset_refusal('fault_track', 0.3)
    assert 'safety key' in estop_reset_refusal('fault_ramp', None)
    assert estop_reset_refusal('fault_walk', 0.0) == ''            # belt stopped (FTMS)
    assert estop_reset_refusal('fault_stopped', 0.3) == ''
    assert estop_reset_refusal('estop', 0.3) == ''


def test_no_motion_flag_only_after_one_second():
    f = NoMotionFlag()
    assert not f.update(0.0, 0.19, 0.0)
    assert not f.update(1.0, 0.19, 0.0)
    assert f.update(1.01, 0.19, 0.0)
    assert 'NO WHEEL MOTION' in no_motion_text(0.19) and '+0.19' in no_motion_text(0.19)


def test_no_motion_flag_negative_command():
    f = NoMotionFlag()
    f.update(0.0, -0.1, 0.0)
    assert f.update(1.5, -0.1, 0.0)


def test_no_motion_flag_clears_on_motion_zero_command_or_no_data():
    for args in ((0.19, 0.1), (0.01, 0.0), (None, 0.0), (0.19, None)):
        f = NoMotionFlag()
        f.update(0.0, 0.19, 0.0)
        assert not f.update(2.0, *args), args      # cleared
        assert not f.update(2.1, 0.19, 0.0), args  # the second counts again from here
        assert not f.update(3.1, 0.19, 0.0), args
        assert f.update(3.2, 0.19, 0.0), args


def test_estop_text_and_flags_in_status_line():
    assert 'frozen' in estop_text(True, True) and 'refused' in estop_text(True, False)
    assert 'bumpless' in estop_text(False, True) and estop_text(False, False) == 'robot e-stop released'
    s = status_line('engaged', est(), '', (0.03, 0, 0), 'normal', '', flags=('ROBOT E-STOP',))
    assert s.startswith('ROBOT E-STOP | ENGAGED')
