from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SetpointConfig:

    """settings for the position and yaw targets sent to PX4"""
    initial_position_ned: tuple[float, float, float] = (0.0, 0.0, -1.7)
    yaw_rate_timeout_s: float = 0.3    # stop turning if no new turn commands come within this time


@dataclass(frozen=True)
class SettleTolerance:
    """How close and how still the drone must be to count as 'at the setpoint'."""
    position_m: float = 0.15
    speed_mps: float = 0.10


@dataclass(frozen=True)
class Setpoint:
    """Where PX4 should fly and which way to face. NED coordinates
    None means 'not controlled' """

    position: tuple[float, float, float]
    yaw_rad: float | None = None
    yaw_rate_radps: float | None = None
    


def is_at_setpoint(*,
    position: tuple[float, float, float],
    velocity: tuple[float, float, float],
    target: tuple[float, float, float],
    tolerance: SettleTolerance,
) -> bool:

    """True when the drone is close to the target and almost still."""
    position_error = math.dist(position, target)
    speed = math.hypot(*velocity)
    return position_error < tolerance.position_m and speed < tolerance.speed_mps
