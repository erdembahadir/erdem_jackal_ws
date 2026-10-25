from erdem_treadmill_tools.belt_logic import BeltCommand, PRESETS, tokenize


def press(cmd, *keys):
    for k in keys:
        assert cmd.press(k)
    return cmd


def test_tokenize():
    assert tokenize('\x1b[A\x1b[B\x1b[C\x1b[D\x1b[5~\x1b[6~') == ['up', 'down', 'right', 'left', 'pgup', 'pgdn']
    assert tokenize('1 q') == ['1', 'space', 'q']
    assert tokenize('\x1b') == [] and tokenize('\x1b[Z1') == ['[', 'Z', '1']


def test_up_from_zero_jumps_to_minimum():
    assert press(BeltCommand(), 'up').speed == 0.28
    assert press(BeltCommand(), 'pgup').speed == 0.28


def test_up_steps_from_minimum():
    assert press(BeltCommand(), 'up', 'up').speed == 0.33
    assert press(BeltCommand(speed=0.5), 'pgup').speed == 0.7


def test_below_minimum_goes_to_zero():
    assert press(BeltCommand(speed=0.28), 'down').speed == 0.0
    assert press(BeltCommand(speed=0.30), 'down').speed == 0.0
    assert press(BeltCommand(speed=0.4), 'pgdn').speed == 0.0
    assert press(BeltCommand(speed=0.33), 'down').speed == 0.28
    assert press(BeltCommand(), 'down').speed == 0.0


def test_max_speed_and_no_float_drift():
    c = BeltCommand(max_speed=0.5)
    for _ in range(30):
        c.press('up')
    assert c.speed == 0.5
    assert press(BeltCommand(max_speed=0.6), '8').speed == 0.6
    c = BeltCommand()
    for _ in range(10):
        c.press('up')
    assert c.speed == 0.73     # 0.28 + 9 * 0.05, rounded


def test_presets():
    assert [PRESETS[str(n)] for n in range(1, 9)] == [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
    assert press(BeltCommand(), '3').speed == 0.5


def test_stop_and_quit():
    c = press(BeltCommand(speed=0.8, incline=3.0), 'space')
    assert c.speed == 0.0 and c.incline == 3.0 and not c.quit
    c = press(BeltCommand(speed=0.8, incline=3.0), 'q')
    assert c.speed == 0.0 and c.quit


def test_incline_limits_and_reset():
    c = BeltCommand(incline_max=2.0)
    press(c, 'right', 'right', 'right')
    assert c.incline == 2.0
    press(c, 'left', 'left', 'left')
    assert c.incline == 0.0
    assert press(BeltCommand(incline=5.0), 'i').incline == 0.0


def test_unknown_key():
    c = BeltCommand(speed=0.5)
    assert not c.press('x') and c.speed == 0.5
    assert not c.press('9') and not c.press('0')
