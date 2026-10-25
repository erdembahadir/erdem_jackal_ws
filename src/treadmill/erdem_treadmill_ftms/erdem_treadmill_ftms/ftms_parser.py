"""Parser of the Bluetooth Fitness Machine Service (FTMS v1.0) treadmill characteristics. Pure Python, no BLE, no ROS.

Treadmill Data (0x2ACD), little endian; a 16-bit flags field, then the fields present in this order:

  bit  field                                   type / unit
  0    Instantaneous Speed  (present if bit0 == 0: "More Data" is inverted)   uint16, 0.01 km/h
  1    Average Speed                           uint16, 0.01 km/h
  2    Total Distance                          uint24, 1 m
  3    Inclination + Ramp Angle Setting        sint16 0.1 %, sint16 0.1 deg
  4    Positive + Negative Elevation Gain      uint16 0.1 m, uint16 0.1 m
  5    Instantaneous Pace                      uint8, 0.1 km/min
  6    Average Pace                            uint8, 0.1 km/min
  7    Expended Energy: total, per hour, per minute   uint16 kcal, uint16 kcal/h, uint8 kcal/min
  8    Heart Rate                              uint8, bpm
  9    Metabolic Equivalent                    uint8, 0.1
  10   Elapsed Time                            uint16, s
  11   Remaining Time                          uint16, s
  12   Force on Belt + Power Output            sint16 N, sint16 W
  13-15 reserved (ignored; reported in 'reserved_flags')

Seen on the lab treadmill (FS-B34A05): flags 0x058C = speed, total distance, inclination + ramp, energy, heart rate,
elapsed time.  Values of 0xFFFF (uint16) / 0x7FFF (sint16) / 0xFF (uint8) / 0xFFFFFF (uint24) mean "not available" in
the spec for several fields; they are returned as None.

Supported Speed Range (0x2AD4): min, max, increment, uint16 0.01 km/h each.
Supported Inclination Range (0x2AD5): min sint16 0.1 %, max sint16 0.1 %, increment uint16 0.1 %.
"""
import struct

FTMS_SERVICE = '00001826-0000-1000-8000-00805f9b34fb'
TREADMILL_DATA = '00002acd-0000-1000-8000-00805f9b34fb'
SPEED_RANGE = '00002ad4-0000-1000-8000-00805f9b34fb'
INCLINE_RANGE = '00002ad5-0000-1000-8000-00805f9b34fb'

FIELDS = ['flags', 'speed_kmh', 'avg_speed_kmh', 'total_distance_m', 'incline_pct', 'ramp_deg', 'elev_gain_pos_m',
          'elev_gain_neg_m', 'pace_kmmin', 'avg_pace_kmmin', 'energy_total_kcal', 'energy_per_hour_kcal',
          'energy_per_min_kcal', 'heart_rate_bpm', 'met', 'elapsed_s', 'remaining_s', 'force_n', 'power_w',
          'reserved_flags']


class FtmsParseError(ValueError):
    pass


class _Reader:
    def __init__(self, data):
        self.data, self.i = bytes(data), 0

    def take(self, fmt, n=None):
        size = struct.calcsize('<' + fmt) if n is None else n
        if self.i + size > len(self.data):
            raise FtmsParseError(f'payload too short: need {self.i + size} bytes, have {len(self.data)}')
        chunk = self.data[self.i:self.i + size]
        self.i += size
        return chunk if n is not None else struct.unpack('<' + fmt, chunk)[0]

    def u24(self):
        b = self.take('', 3)
        return b[0] | (b[1] << 8) | (b[2] << 16)


def _na(v, sentinel, scale=1.0):
    return None if v == sentinel else v * scale


def parse_treadmill_data(data):
    """dict with every FIELDS key (None when absent); raises FtmsParseError on a short payload."""
    r = _Reader(data)
    flags = r.take('H')
    out = dict.fromkeys(FIELDS)
    out['flags'] = flags
    if not flags & 0x0001:
        out['speed_kmh'] = r.take('H') * 0.01
    if flags & 0x0002:
        out['avg_speed_kmh'] = r.take('H') * 0.01
    if flags & 0x0004:
        out['total_distance_m'] = _na(r.u24(), 0xFFFFFF)
    if flags & 0x0008:
        out['incline_pct'] = _na(r.take('h'), 0x7FFF, 0.1)
        out['ramp_deg'] = _na(r.take('h'), 0x7FFF, 0.1)
    if flags & 0x0010:
        out['elev_gain_pos_m'] = _na(r.take('H'), 0xFFFF, 0.1)
        out['elev_gain_neg_m'] = _na(r.take('H'), 0xFFFF, 0.1)
    if flags & 0x0020:
        out['pace_kmmin'] = r.take('B') * 0.1
    if flags & 0x0040:
        out['avg_pace_kmmin'] = r.take('B') * 0.1
    if flags & 0x0080:
        out['energy_total_kcal'] = _na(r.take('H'), 0xFFFF)
        out['energy_per_hour_kcal'] = _na(r.take('H'), 0xFFFF)
        out['energy_per_min_kcal'] = _na(r.take('B'), 0xFF)
    if flags & 0x0100:
        out['heart_rate_bpm'] = r.take('B')
    if flags & 0x0200:
        out['met'] = r.take('B') * 0.1
    if flags & 0x0400:
        out['elapsed_s'] = r.take('H')
    if flags & 0x0800:
        out['remaining_s'] = r.take('H')
    if flags & 0x1000:
        out['force_n'] = _na(r.take('h'), 0x7FFF)
        out['power_w'] = _na(r.take('h'), 0x7FFF)
    out['reserved_flags'] = flags & 0xE000
    return out


def parse_speed_range(data):
    """(min, max, increment) in km/h."""
    r = _Reader(data)
    return tuple(r.take('H') * 0.01 for _ in range(3))


def parse_incline_range(data):
    """(min, max, increment) in %."""
    r = _Reader(data)
    return r.take('h') * 0.1, r.take('h') * 0.1, r.take('H') * 0.1


def kmh_to_ms(v):
    return None if v is None else v / 3.6
