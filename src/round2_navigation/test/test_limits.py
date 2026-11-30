import math

import pytest

from round2_navigation.limits import fresh_command, limit_command


@pytest.mark.parametrize('v,w', [(math.nan, 0), (0.1, math.inf),
                                (-math.inf, 1), (0.2, math.nan)])
def test_nonfinite_commands_stop(v, w):
    assert limit_command(v, w) == (0.0, 0.0)


def test_pure_rotation_stops_ackermann_vehicle():
    assert limit_command(0.0, 1.2) == (0.0, 0.0)


def test_speed_saturation_preserves_executable_curvature():
    assert limit_command(0.6, 0.3) == pytest.approx((0.3, 0.15))
    assert limit_command(-0.3, -0.2) == pytest.approx((-0.15, -0.1))


@pytest.mark.parametrize('v,w', [(0.2, 5), (0.2, -5), (-0.1, 5), (-0.1, -5)])
def test_turning_radius_limit_in_both_directions(v, w):
    bounded_v, bounded_w = limit_command(v, w)
    assert bounded_v == v
    assert bounded_w == pytest.approx(math.copysign(abs(v) / 0.6, w))


def test_timeout_stops_even_when_command_is_nonzero():
    command = (0.2, 0.1)
    assert fresh_command(command, None, 12.0, 0.5) == (0.0, 0.0)
    assert fresh_command(command, 12.0, 12.49, 0.5) == command
    assert fresh_command(command, 12.0, 12.50, 0.5) == (0.0, 0.0)
    assert fresh_command(command, 12.0, 10.0, 0.5) == (0.0, 0.0)


@pytest.mark.parametrize('radius', [0.0, -0.6, math.inf, math.nan])
def test_invalid_geometry_is_rejected(radius):
    with pytest.raises(ValueError):
        limit_command(0.2, 0.1, minimum_turning_radius=radius)
