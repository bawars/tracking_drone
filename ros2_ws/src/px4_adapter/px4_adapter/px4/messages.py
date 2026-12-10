"""Building PX4 command messages and reading PX4's answers.

Plain functions: no ROS node, no publishing, no logging, no decisions """

from dataclasses import dataclass
from builtin_interfaces.msg import Time

from px4_msgs.msg import (
    OffboardControlMode, 
    TrajectorySetpoint,
    VehicleCommand, 
    VehicleCommandAck, 
    VehicleAttitude, 
    VehicleLocalPosition,
)

from px4_adapter.domain.flight_sequence import AckOutcome, FlightAction
from px4_adapter.domain.setpoints import Setpoint

from px4_adapter.px4.protocol import (
    ARM,
    CMD_ARM_DISARM,
    CMD_LAND,
    CMD_SET_MODE,
    MAV_COMP_ID_AUTOPILOT,
    PX4_BASE_MODE_CUSTOM,
    PX4_MAIN_MODE_OFFBOARD,
    SOURCE_COMPONENT_ID,
    SOURCE_SYSTEM_ID,
    TARGET_SYSTEM_ID,
)


# Which PX4 command number each request is sent as.
_COMMAND_IDS = {
    FlightAction.REQUEST_OFFBOARD: CMD_SET_MODE,
    FlightAction.REQUEST_ARM: CMD_ARM_DISARM,
    FlightAction.REQUEST_LAND: CMD_LAND,
}


def build_command(action: FlightAction, timestamp_us: int) -> VehicleCommand:
    """The PX4 command message for a flight-sequence request."""
    msg = VehicleCommand()
    msg.timestamp = timestamp_us
    msg.command = _COMMAND_IDS[action]

    if action == FlightAction.REQUEST_OFFBOARD:
        msg.param1 = PX4_BASE_MODE_CUSTOM
        msg.param2 = PX4_MAIN_MODE_OFFBOARD
    elif action == FlightAction.REQUEST_ARM:
        msg.param1 = ARM
    # REQUEST_LAND needs no params; unset params stay 0.0, as before.

    msg.target_system = TARGET_SYSTEM_ID
    msg.target_component = MAV_COMP_ID_AUTOPILOT
    msg.source_system = SOURCE_SYSTEM_ID
    msg.source_component = SOURCE_COMPONENT_ID
    msg.from_external = True      # command comes from outside PX4
    return msg

def build_heartbeat(timestamp_us: int) -> OffboardControlMode:
    """Message for communicating 'still in control' i.e. Offboard mode; 
    tells PX4 we steer by position"""
    
    msg = OffboardControlMode()
    msg.timestamp = timestamp_us
    msg.position = True
    msg.velocity = False
    msg.acceleration = False
    msg.attitude = False
    msg.body_rate = False
    msg.thrust_and_torque = False
    msg.direct_actuator = False
    return msg

def build_trajectory_setpoint(setpoint: Setpoint, timestamp_us: int) -> TrajectorySetpoint:
    """Target message for PX4. None becomes NaN ('not controlled')."""
    msg = TrajectorySetpoint()
    msg.timestamp = timestamp_us
    msg.position = setpoint.position
    # with a position set, PX4 adds this velocity on top of its position correction
    msg.velocity = [float('nan')] * 3 if setpoint.velocity is None else setpoint.velocity
    msg.yaw = float('nan') if setpoint.yaw_rad is None else setpoint.yaw_rad
    msg.yawspeed = float('nan') if setpoint.yaw_rate_radps is None else setpoint.yaw_rate_radps
    return msg


def is_addressed_to_us(ack: VehicleCommandAck) -> bool:
    """True if this answer was sent to this node (not another sender)."""
    return (ack.target_system == SOURCE_SYSTEM_ID
            and ack.target_component == SOURCE_COMPONENT_ID)


def is_answer_to(ack: VehicleCommandAck, awaited: FlightAction | None) -> bool:
    """True if this answer is for the request we're currently waiting on.

    Rejects late or stray answers, e.g. an answer to an old offboard request
    arriving while we wait for the arm answer.
    """
    return awaited is not None and ack.command == _COMMAND_IDS[awaited]


def ack_outcome(result: int) -> AckOutcome:
    """Translate PX4's answer code into what it means for the flight sequence."""
    if result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
        return AckOutcome.ACCEPTED
    if result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
        return AckOutcome.IN_PROGRESS
    if result == VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
        return AckOutcome.RETRYABLE_FAILURE
    return AckOutcome.TERMINAL_FAILURE



@dataclass(frozen=True)
class LocalPositionNed:
    """Drone position (m) and velocity (m/s) from PX4, in NED."""

    position: tuple[float, float, float]
    velocity: tuple[float, float, float]


def read_local_position(msg: VehicleLocalPosition) -> LocalPositionNed | None:
    """Position and velocity from PX4, or None if PX4 marks any of them invalid."""
    if not (msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid):
        return None
    return LocalPositionNed(
        position=(msg.x, msg.y, msg.z),
        velocity=(msg.vx, msg.vy, msg.vz),
    )


def read_attitude_xyzw(msg: VehicleAttitude) -> tuple[float, float, float, float]:
    """PX4 sends the quaternion as (w, x, y, z); return it as (x, y, z, w)."""
    w, x, y, z = msg.q
    return (float(x), float(y), float(z), float(w))


def px4_time_to_ros(timestamp_us: int) -> Time:
    """PX4 timestamp (microseconds) as a ROS Time message."""
    seconds, remaining_us = divmod(timestamp_us, 1_000_000)
    return Time(sec=seconds, nanosec=remaining_us * 1_000)
