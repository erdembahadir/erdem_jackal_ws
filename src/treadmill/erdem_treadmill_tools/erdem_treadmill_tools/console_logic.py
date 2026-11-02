"""Status and refusal logic of station_keeping_console (no ROS, no terminal)."""
import math

BELT_RUNNING = 0.01      # [m/s] belt speed or target above this = running
ROBOT_MOVING = 0.03      # [m/s] robot speed above this = moving
ESTIMATE_STALE = 1.0     # [s] no estimate message for this long = the estimator is not running
CMD_NONZERO = 0.05       # [m/s] controller command above this = the wheels should turn (smaller ones may not overcome friction)
WHEEL_STILL = 0.03       # [m/s] wheel speed below this = not moving (3 sigma of the sim wheel noise)
NO_MOTION_TIME = 1.0     # [s] command without wheel motion for this long is flagged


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


def capture_refusal(robot_speed, engaged):
    """Refusal reason for the reference capture / estimator reset ('' = allowed).  No belt check here: FTMS reports the console
    setpoint, not the belt (28 Oct), so it cannot tell a stopped belt; the localizer's onboard stillness check (consecutive scans
    + IMU) refuses a capture on a moving belt or robot by itself."""
    if engaged:
        return 'controller is engaged: disengage first'
    if robot_speed is None:
        return 'no robot odometry yet'
    if abs(robot_speed) > ROBOT_MOVING:
        return f'robot is moving ({robot_speed:+.2f} m/s)'
    return ''


ALARM = '!!! PULL THE SAFETY KEY !!!'


def alarm_text(sup):
    """Loud alarm for a supervisor fault ('' = none).  Any latched fault: the belt must be stopped by hand (safety key)."""
    if sup.startswith('fault') or sup == 'estop':
        detail = {'fault_track': 'station keeping continues until the belt has stopped',
                  'fault_walk': 'estimate lost: robot walking at the last belt speed estimate, then ramps to zero',
                  'fault_ramp': 'robot ramping to zero', 'fault_stopped': 'robot stopped',
                  'fault_teleop': 'teleop has the robot', 'estop': 'zero command'}.get(sup, sup)
        return f'{ALARM} supervisor {sup}: {detail}'
    return ''


class NoMotionFlag:
    """Controller commands velocity but the wheels do not move (mux locked, motors off, stalled).  None = no data, no flag."""

    def __init__(self):
        self.since = None

    def update(self, t, v_cmd, v_wheel):
        if v_cmd is None or v_wheel is None or abs(v_cmd) < CMD_NONZERO or abs(v_wheel) >= WHEEL_STILL:
            self.since = None
            return False
        if self.since is None:
            self.since = t
        return t - self.since > NO_MOTION_TIME


def no_motion_text(v_cmd):
    return f'COMMAND BUT NO WHEEL MOTION (v_cmd {v_cmd:+.2f} m/s)'


def estop_text(active, engaged):
    """Line printed when the robot e-stop changes."""
    if active:
        return 'robot e-stop ACTIVE: ' + ('integrators frozen, command held at zero' if engaged else 'engage is refused until it is released')
    return 'robot e-stop released' + (': bumpless restart, integrators reset' if engaged else '')


def estop_reset_refusal(sup, belt_speed):
    """The reset ends the fault phase: refused while the robot still tracks / walks / ramps on a belt not known to be stopped."""
    if sup in ('fault_track', 'fault_walk', 'fault_ramp') and (belt_speed is None or belt_speed > BELT_RUNNING):
        what = 'no /treadmill/state' if belt_speed is None else f'belt at {belt_speed:.2f} m/s'
        return f'fault walk in progress and {what}: pull the safety key first (reset would stop the robot on the moving belt)'
    return ''


def capture_warning(belt_setpoint):
    """Warning only (never a refusal): the FTMS setpoint is not 0.  belt_setpoint: /treadmill/state speed (= console setpoint) or None."""
    if belt_setpoint is not None and belt_setpoint > BELT_RUNNING:
        return (f'note: FTMS shows {belt_setpoint:.2f} m/s, but that is the console setpoint, not the belt; '
                'the localizer refuses the capture itself if the belt or the robot moves')
    return ''


def parse_mode(text):
    """'engaged' | 'disengaged,<reason>' -> (engaged, reason)."""
    if text == 'engaged':
        return True, ''
    mode, _, reason = text.partition(',')
    return False, reason


PUSHES = {      # key -> (description, (fx, fy, tz)) in the world frame; force/duration as in the experiment runner
    'i': ('push +x (forward)', (1, 0, 0)), 'k': ('push -x (backward)', (-1, 0, 0)),
    'j': ('push +y (left)', (0, 1, 0)), 'l': ('push -y (right)', (0, -1, 0)),
    'u': ('yaw kick + (left)', (0, 0, 1)), 'o': ('yaw kick - (right)', (0, 0, -1))}
PUSH_FORCE, PUSH_TORQUE, PUSH_TIME = 120.0, 10.0, 0.1   # [N], [N m], [s]


def push_wrench(key):
    """(text, fx, fy, tz) for a disturbance key."""
    name, (ax, ay, az) = PUSHES[key]
    fx, fy, tz = ax * PUSH_FORCE, ay * PUSH_FORCE, az * PUSH_TORQUE
    amount = f'{abs(tz):.0f} N m' if az else f'{PUSH_FORCE:.0f} N'
    return f'{name}: {amount} for {PUSH_TIME} s', fx, fy, tz


def status_line(mode, est, valid_reason, setpoint, sup, message, width=0, peaks=None, flags=()):
    """One status line.  est: TreadmillEstimate or None.  peaks: (|y| mm, |yaw| deg) since the last push.  flags: shown up front."""
    if est is None:
        pose = 'x --- y --- yaw --- vb ---'
    else:
        yaw_err = math.degrees(math.remainder(est.yaw - setpoint[2], 2 * math.pi))
        pose = (f'x {est.x:+.3f} y {1000 * est.y:+.1f}mm yaw {yaw_err:+.1f}deg vb {est.belt_speed:.2f}')
        if peaks is not None:
            pose += f' | peak y {peaks[0]:.1f}mm yaw {peaks[1]:.1f}deg'
    alarm = alarm_text(sup)
    parts = ([alarm] if alarm else []) + list(flags) + [mode.upper(), pose, 'est OK' if not valid_reason else 'est INVALID: ' + valid_reason, f'sup {sup or "?"}']
    if message:
        parts.append('>> ' + message)
    line = ' | '.join(parts)
    return line[:width - 1] if width > 0 else line
