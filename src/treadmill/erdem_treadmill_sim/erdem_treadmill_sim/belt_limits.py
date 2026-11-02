"""Belt speed limits of the simulated treadmill (no ROS).  The YAML stores the console's minimum in km/h; m/s is computed, never rounded."""


def min_speed_ms(min_kmh):
    return min_kmh / 3.6


def below_minimum(v, v_min):
    """A non-zero command below the minimum is rejected: the belt is stopped or at least this fast.  Strict: the minimum itself is accepted."""
    return v < v_min
