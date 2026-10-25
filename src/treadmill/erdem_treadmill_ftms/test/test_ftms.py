"""FTMS parser tests with synthetic payloads built from the FTMS v1.0 spec, plus the belt-acceleration helper."""
import os
import re
import struct

import numpy as np
import pytest

from erdem_treadmill_ftms.belt_accel import find_ramps
from erdem_treadmill_ftms.ftms_parser import (
    FtmsParseError, parse_incline_range, parse_speed_range, parse_treadmill_data)


def u24(v):
    return bytes((v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF))


def test_seen_flags_0x058c():
    # speed 3.50 km/h, distance 1234 m, incline 2.5 %, ramp 1.4 deg, energy 56 kcal / 300 kcal/h / 5 kcal/min,
    # heart rate 0, elapsed 600 s
    p = (struct.pack('<HH', 0x058C, 350) + u24(1234) + struct.pack('<hh', 25, 14) + struct.pack('<HHB', 56, 300, 5)
         + struct.pack('<B', 0) + struct.pack('<H', 600))
    d = parse_treadmill_data(p)
    assert d['flags'] == 0x058C
    assert d['speed_kmh'] == pytest.approx(3.5)
    assert d['total_distance_m'] == 1234
    assert d['incline_pct'] == pytest.approx(2.5) and d['ramp_deg'] == pytest.approx(1.4)
    assert (d['energy_total_kcal'], d['energy_per_hour_kcal'], d['energy_per_min_kcal']) == (56, 300, 5)
    assert d['heart_rate_bpm'] == 0 and d['elapsed_s'] == 600
    assert d['avg_speed_kmh'] is None and d['remaining_s'] is None


def test_all_fields():
    flags = 0x1FFE            # bit0 = 0 -> speed present; bits 1..12 all present
    p = (struct.pack('<H', flags) + struct.pack('<H', 1000) + struct.pack('<H', 950) + u24(70000)
         + struct.pack('<hh', -30, -17) + struct.pack('<HH', 123, 45) + struct.pack('<BB', 60, 62)
         + struct.pack('<HHB', 10, 200, 3) + struct.pack('<BB', 120, 85) + struct.pack('<HH', 61, 59)
         + struct.pack('<hh', -12, 150))
    d = parse_treadmill_data(p)
    assert d['speed_kmh'] == pytest.approx(10.0) and d['avg_speed_kmh'] == pytest.approx(9.5)
    assert d['total_distance_m'] == 70000
    assert d['incline_pct'] == pytest.approx(-3.0) and d['ramp_deg'] == pytest.approx(-1.7)
    assert d['elev_gain_pos_m'] == pytest.approx(12.3) and d['elev_gain_neg_m'] == pytest.approx(4.5)
    assert d['pace_kmmin'] == pytest.approx(6.0) and d['avg_pace_kmmin'] == pytest.approx(6.2)
    assert d['heart_rate_bpm'] == 120 and d['met'] == pytest.approx(8.5)
    assert d['elapsed_s'] == 61 and d['remaining_s'] == 59
    assert d['force_n'] == -12 and d['power_w'] == 150


def test_more_data_bit_means_no_speed():
    d = parse_treadmill_data(struct.pack('<HH', 0x0401, 42))       # bit0 set: no speed; elapsed time only
    assert d['speed_kmh'] is None and d['elapsed_s'] == 42


def test_not_available_values():
    p = struct.pack('<HH', 0x0088, 100) + struct.pack('<hh', 0x7FFF, 0x7FFF) + struct.pack('<HHB', 0xFFFF, 0xFFFF, 0xFF)
    d = parse_treadmill_data(p)
    assert d['incline_pct'] is None and d['ramp_deg'] is None
    assert d['energy_total_kcal'] is None and d['energy_per_min_kcal'] is None


def test_reserved_flags_reported():
    d = parse_treadmill_data(struct.pack('<HH', 0x2000, 100))
    assert d['reserved_flags'] == 0x2000 and d['speed_kmh'] == pytest.approx(1.0)


def test_short_payload_raises():
    with pytest.raises(FtmsParseError):
        parse_treadmill_data(struct.pack('<H', 0x058C) + b'\x01')
    with pytest.raises(FtmsParseError):
        parse_treadmill_data(b'\x00')


def test_ranges():
    assert parse_speed_range(struct.pack('<HHH', 100, 1600, 10)) == pytest.approx((1.0, 16.0, 0.1))
    assert parse_incline_range(struct.pack('<hhH', 0, 150, 5)) == pytest.approx((0.0, 15.0, 0.5))


def test_logger_never_writes():
    """This version is read-only: no GATT write anywhere in the package."""
    pkg = os.path.join(os.path.dirname(__file__), '..', 'erdem_treadmill_ftms')
    for f in os.listdir(pkg):
        if f.endswith('.py'):
            text = open(os.path.join(pkg, f)).read()
            assert not re.search(r'write_gatt|00002ad9|\.write\(', text.replace('self.f.write', ''), re.I), f'{f} writes to the treadmill'


def test_belt_accel_ramps():
    # 10 Hz samples, quantised to 0.01 km/h: 0 -> 1.0 m/s at 0.6 m/s^2, hold, 1.0 -> 0.5 at -0.8 m/s^2
    t = np.arange(0, 12, 0.1)
    v = np.piecewise(t, [t < 1, (t >= 1) & (t < 1 + 1 / 0.6), (t >= 1 + 1 / 0.6) & (t < 6), t >= 6],
                     [0.0, lambda s: 0.6 * (s - 1), 1.0, lambda s: np.maximum(0.5, 1.0 - 0.8 * (s - 6))])
    v = np.round(v * 3.6 / 0.01) * 0.01 / 3.6
    ramps = find_ramps(t, v, min_step=0.1)
    assert len(ramps) == 2
    assert ramps[0][4] == pytest.approx(0.6, rel=0.1) and ramps[1][4] == pytest.approx(-0.8, rel=0.1)


def test_belt_accel_coarse_flag():
    t = np.arange(0, 6, 0.5)                    # 2 Hz: a 0.6 s ramp has no inner samples
    v = np.where(t < 2, 0.3, 0.8)
    r = find_ramps(t, v, min_step=0.1)
    assert len(r) == 1 and r[0][5] is True       # coarse estimate flagged
