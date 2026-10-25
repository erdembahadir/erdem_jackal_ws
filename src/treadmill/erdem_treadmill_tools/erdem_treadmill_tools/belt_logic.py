"""Key -> belt command logic of keyboard_belt (no ROS, no terminal)."""
from dataclasses import dataclass

UP, DOWN, LEFT, RIGHT = 'up', 'down', 'left', 'right'
PGUP, PGDN = 'pgup', 'pgdn'
SPACE, INCLINE_ZERO, QUIT = 'space', 'i', 'q'

ESCAPES = {'\x1b[A': UP, '\x1b[B': DOWN, '\x1b[C': RIGHT, '\x1b[D': LEFT,
           '\x1b[5~': PGUP, '\x1b[6~': PGDN, '\x1bOA': UP, '\x1bOB': DOWN, '\x1bOC': RIGHT, '\x1bOD': LEFT}
PRESETS = {str(n): round(0.3 + 0.1 * (n - 1), 3) for n in range(1, 9)}   # '1'..'8' -> 0.3..1.0 m/s


def tokenize(data):
    """Split a chunk read from the terminal into key names (arrows / page keys by name, other characters as is)."""
    keys, i = [], 0
    while i < len(data):
        if data[i] == '\x1b':
            for n in (4, 3):
                if data[i:i + n] in ESCAPES:
                    keys.append(ESCAPES[data[i:i + n]])
                    i += n
                    break
            else:               # lone ESC or unknown sequence: drop the escape character only
                i += 1
            continue
        keys.append('space' if data[i] == ' ' else data[i])
        i += 1
    return keys


@dataclass
class BeltCommand:
    speed: float = 0.0          # commanded belt speed magnitude [m/s]
    incline: float = 0.0        # commanded incline [%]
    min_speed: float = 0.28     # the belt is stopped or at least this fast
    max_speed: float = 1.0
    incline_min: float = 0.0
    incline_max: float = 15.0
    quit: bool = False

    def _set_speed(self, v):
        v = round(v, 4)
        if v <= 0.0 or v < self.min_speed - 1e-9:
            v = 0.0
        self.speed = min(v, self.max_speed) if v > 0.0 else 0.0

    def _step_speed(self, delta):
        v = self.speed + delta
        if delta > 0.0 and 0.0 < v < self.min_speed:
            v = self.min_speed          # from stopped, jump to the minimum
        self._set_speed(v)

    def _set_incline(self, v):
        self.incline = round(min(max(v, self.incline_min), self.incline_max), 4)

    def press(self, key):
        """Apply one key; returns True if the key is known (a publish is then due)."""
        if key == UP:
            self._step_speed(0.05)
        elif key == DOWN:
            self._step_speed(-0.05)
        elif key == PGUP:
            self._step_speed(0.2)
        elif key == PGDN:
            self._step_speed(-0.2)
        elif key == RIGHT:
            self._set_incline(self.incline + 1.0)
        elif key == LEFT:
            self._set_incline(self.incline - 1.0)
        elif key in PRESETS:
            self._set_speed(PRESETS[key])
        elif key == SPACE:
            self._set_speed(0.0)
        elif key == INCLINE_ZERO:
            self._set_incline(0.0)
        elif key == QUIT:
            self._set_speed(0.0)
            self.quit = True
        else:
            return False
        return True
