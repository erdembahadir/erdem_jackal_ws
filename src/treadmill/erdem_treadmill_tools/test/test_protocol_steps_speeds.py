"""protocol_steps --belt-kmh: 1.0 / 1.5 / 2.0 km/h accepted (2.0 added 11 Nov), anything else refused."""
import pytest

from erdem_treadmill_tools.protocol_steps import SPEEDS_KMH, build_parser


@pytest.mark.parametrize('kmh', ['1.0', '1.5', '2.0'])
def test_accepted(kmh):
    a = build_parser().parse_args(['--controller', 'pid', '--belt-kmh', kmh])
    assert a.belt_kmh == float(kmh)


@pytest.mark.parametrize('kmh', ['0.5', '2.5', '3.0'])
def test_refused(kmh):
    with pytest.raises(SystemExit):
        build_parser().parse_args(['--controller', 'pid', '--belt-kmh', kmh])


def test_speeds():
    assert SPEEDS_KMH == (1.0, 1.5, 2.0)
