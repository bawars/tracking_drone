from enum import Enum, auto

from px4_adapter.px4_constants import (
    CMD_SET_MODE,
    CMD_ARM_DISARM,
    CMD_ACCEPTED,
)


class FlightState(Enum):
    STARTING = auto()
    AWAITING_OFFBOARD_ACK = auto()
    AWAITING_ARM_ACK = auto()
    OFFBOARD_ACTIVE = auto()
    FAILED = auto()
    LANDING = auto()


class FlightAction(Enum):
    REQUEST_OFFBOARD = auto()
    REQUEST_ARM = auto()
    REQUEST_LAND = auto()


    