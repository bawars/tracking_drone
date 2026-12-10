import math

import pytest

from control.geometry import follow_standoff_m


def test_standoff_at_30_degrees():
    assert follow_standoff_m(3.0, math.radians(30)) == pytest.approx(5.196, abs=1e-3)
    assert follow_standoff_m(5.0, math.radians(30)) == pytest.approx(8.660, abs=1e-3)


def test_standoff_equals_height_at_45_degrees():
    assert follow_standoff_m(4.0, math.radians(45)) == pytest.approx(4.0)


@pytest.mark.parametrize('angle_rad', [0.0, math.pi / 2, -0.1, math.nan])
def test_rejects_angle_outside_0_to_90_degrees(angle_rad):
    with pytest.raises(ValueError):
        follow_standoff_m(3.0, angle_rad)


@pytest.mark.parametrize('height_m', [0.0, -1.0, math.nan])
def test_rejects_height_that_is_not_positive(height_m):
    with pytest.raises(ValueError):
        follow_standoff_m(height_m, math.radians(30))
