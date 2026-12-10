import math

from px4_adapter.domain.setpoints import Setpoint
from px4_adapter.px4.messages import build_trajectory_setpoint


def test_no_velocity_is_sent_as_nan():
    msg = build_trajectory_setpoint(Setpoint(position=(1.0, 2.0, -3.0)), timestamp_us=0)
    # NaN tells PX4 "not controlled", so only the position steers
    assert all(math.isnan(v) for v in msg.velocity)


def test_velocity_is_sent_with_the_position():
    setpoint = Setpoint(position=(1.0, 2.0, -3.0), velocity=(0.0, 1.0, 0.0))
    msg = build_trajectory_setpoint(setpoint, timestamp_us=0)
    assert list(msg.velocity) == [0.0, 1.0, 0.0]
    assert list(msg.position) == [1.0, 2.0, -3.0]
