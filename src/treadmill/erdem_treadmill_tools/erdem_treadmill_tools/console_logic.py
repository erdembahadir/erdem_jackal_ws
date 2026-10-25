"""Status and refusal logic of station_keeping_console (no ROS, no terminal)."""
import math

BELT_RUNNING = 0.01      # [m/s] belt speed or target above this = running
ROBOT_MOVING = 0.03      # [m/s] robot speed above this = moving
ESTIMATE_STALE = 1.0     # [s] no estimate message for this long = the estimator is not running


def invalid_reason(ref_points, est, est_age, last_reject=''):
    """Why the estimate is not valid ('' = valid).  ref_points: None = no reference cloud seen yet."""
    if ref_points is None:
        return 'no reference captured: press r'
    if ref_points <= 0:
        return 'reference is empty: press r again with the belt stopped and the robot at rest at x0'
    if est is None or est_age > ESTIMATE_STALE:
        return 'no estimate: the EKF is waiting for a valid lidar pose (press r if the reference is old)'
    if not est.valid:
        text = f'no accepted lidar update for {est.lidar_age:.1f} s'
        return text + (f' (last reject: {last_reject})' if last_reject else '')
    return ''


def capture_refusal(belt_speed, belt_target, robot_speed, engaged):
    """Refusal reason for the reference capture / estimator reset ('' = allowed)."""
    if engaged:
        return 'controller is engaged: disengage first'
    if belt_speed is None:
        return 'no /treadmill/state yet'
    if belt_speed > BELT_RUNNING or belt_target > BELT_RUNNING:
        return f'belt is running ({belt_speed:.2f} m/s, target {belt_target:.2f}): stop it first'
    if robot_speed is None:
        return 'no robot odometry yet'
    if abs(robot_speed) > ROBOT_MOVING:
        return f'robot is moving ({robot_speed:+.2f} m/s)'
    return ''


def parse_mode(text):
    """'engaged' | 'disengaged,<reason>' -> (engaged, reason)."""
    if text == 'engaged':
        return True, ''
    mode, _, reason = text.partition(',')
    return False, reason


def status_line(mode, est, valid_reason, setpoint, sup, message, width=0):
    """One status line.  est: TreadmillEstimate or None."""
    if est is None:
        pose = 'x --- y --- yaw_err --- vb ---'
    else:
        yaw_err = math.degrees(math.remainder(est.yaw - setpoint[2], 2 * math.pi))
        pose = (f'x {est.x:+.3f} y {est.y:+.3f} yaw_err {yaw_err:+.1f}deg vb {est.belt_speed:.2f}')
    parts = [mode.upper(), pose, 'est OK' if not valid_reason else 'est INVALID: ' + valid_reason, f'sup {sup or "?"}']
    if message:
        parts.append('>> ' + message)
    line = ' | '.join(parts)
    return line[:width - 1] if width > 0 else line
