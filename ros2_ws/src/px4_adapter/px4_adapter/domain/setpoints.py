from dataclasses import dataclass, replace
from enum import Enum, auto
import math
from px4_adapter.domain.validation import require_positive
from px4_adapter.domain.frames import enu_to_ned, yaw_enu_to_ned, yaw_rate_enu_to_ned

@dataclass(frozen=True)
class SetpointConfig:

    """settings for the position and yaw targets sent to PX4"""
    takeoff_height_m: float = 1.7
    yaw_rate_timeout_s: float = 0.3    # stop turning if no new turn commands come within this time
    velocity_timeout_s: float = 0.3    # stop adding velocity if no new velocity comes within this time

    def __post_init__(self) -> None:
        require_positive("takeoff_height_m", self.takeoff_height_m)
        require_positive("yaw_rate_timeout_s", self.yaw_rate_timeout_s)
        require_positive("velocity_timeout_s", self.velocity_timeout_s)


@dataclass(frozen=True)
class SettleTolerance:
    """How close and how still the drone must be to count as 'at the setpoint'."""
    position_m: float = 0.15
    speed_mps: float = 0.10

    def __post_init__(self) -> None:
        require_positive("position_m", self.position_m)
        require_positive("speed_mps", self.speed_mps)

@dataclass(frozen=True)
class Setpoint:
    """Where PX4 should fly, which way to face, and how fast to move on top of the position. NED coordinates
    None means 'not controlled' """

    position: tuple[float, float, float]
    yaw_rad: float | None = None
    yaw_rate_radps: float | None = None
    velocity: tuple[float, float, float] | None = None   # feed-forward, m/s; PX4 adds it to its position correction
    

class YawMode(Enum):
    IGNORE = auto() # don't control the heading
    ANGLE = auto() # face a fixed direction (i.e. angle cmd)
    RATE = auto()   # turn at a fixed speed


@dataclass(frozen=True)
class SetpointCommand:
    """One command incoming from the controller, in ENU."""
    position_enu: tuple[float, float, float] | None # None means "keep flying to the current target"
    yaw_mode: YawMode
    yaw_rad_enu: float = 0.0
    yaw_rate_radps_enu: float = 0.0
    velocity_enu: tuple[float, float, float] | None = None   # None means "no velocity", not "keep the old one"

    def is_finite(self) -> bool:
        """Check if numbers commanded by controller are valid (Nan/inf.)"""
        numbers = []
        if self.position_enu is not None:
            numbers.extend(self.position_enu)

        if self.velocity_enu is not None:
            numbers.extend(self.velocity_enu)

        if self.yaw_mode == YawMode.ANGLE:
            numbers.append(self.yaw_rad_enu)
        elif self.yaw_mode == YawMode.RATE:
            numbers.append(self.yaw_rate_radps_enu)

        return all(math.isfinite(n) for n in numbers)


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


class SetpointManager:
    """Remembers where to fly, which way to face, and with what velocity.
    Times are seconds and all the same clock"""

    def __init__(self, config: SetpointConfig):
        self._config = config
        self._setpoint = Setpoint(position = (0.0, 0.0, -config.takeoff_height_m)) # start point = PX4's origin; NED z points down --> "up" is negative
        self._rate_received_s: float | None = None # only set while turning at a rate
        self._velocity_received_s: float | None = None # only set while a velocity is being sent

    @property
    def current(self) -> Setpoint:
        return self._setpoint

    def apply(self, command: SetpointCommand, now_s: float) -> bool:
        """Replaces current target with new incoming command.
        Returns false and changes nothing if command is NaN of infinite"""

        if not command.is_finite():
            return False

        if command.position_enu is None:
            position = self._setpoint.position
        else:
            position = enu_to_ned(command.position_enu)

        velocity = None if command.velocity_enu is None else enu_to_ned(command.velocity_enu)
        self._velocity_received_s = None if velocity is None else now_s

        self._rate_received_s = None    # new command ends earlier turn command

        if command.yaw_mode == YawMode.ANGLE:
            self._setpoint = Setpoint(
                                    position=position,
                                    yaw_rad = yaw_enu_to_ned(command.yaw_rad_enu),
                                    velocity=velocity,
                                    )

        elif command.yaw_mode == YawMode.RATE:
            self._setpoint = Setpoint(
                position=position,
                yaw_rate_radps = yaw_rate_enu_to_ned(command.yaw_rate_radps_enu),
                velocity=velocity,
            )
            self._rate_received_s = now_s

        else:
            self._setpoint = Setpoint(position=position, velocity=velocity)

        return True

    
    def tick(self, now_s: float) -> Setpoint:
        """Called every timer cycle: stop turning or adding velocity if that command is too old.
        Position and heading angle are kept: "be here" is safe to hold, "keep moving" is not"""

        if self._rate_received_s is not None:
            age_s = now_s - self._rate_received_s

            if age_s > self._config.yaw_rate_timeout_s or age_s < 0:
                self._setpoint = replace(self._setpoint, yaw_rate_radps=None)
                self._rate_received_s = None

        if self._velocity_received_s is not None:
            age_s = now_s - self._velocity_received_s

            if age_s > self._config.velocity_timeout_s or age_s < 0:
                self._setpoint = replace(self._setpoint, velocity=None)
                self._velocity_received_s = None
    
        return self._setpoint


