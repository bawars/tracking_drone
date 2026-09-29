from dataclasses import dataclass

@dataclass(frozen=True)
class SetpointConfig:

    """settings for the position and yaw targets sent to PX4"""

    initial_position_ned: tuple[float, float, float] = (0.0, 0.0, -1.30)
    yaw_rate_timeout_s: float = 0.3    # stop turning if no new turn commands come within this time


@dataclass(frozen=True)
class SettleTolerance:
    """How close and how still the drone must be to count as 'at the setpoint'."""
    position_m: float = 0.15
    speed_mps: float = 0.10
