import rclpy
from rclpy.node import Node


from px4_msgs.msg import (OffboardControlMode, 
                            TrajectorySetpoint, 
                            VehicleCommand, 
                            VehicleCommandAck,
                            VehicleStatus,
                        )

from drone_interfaces.msg import DroneCommand

from px4_adapter.flight_sequence import (
    FlightAction,
    FlightSequence,
    FlightState,
    AckOutcome
)

from px4_adapter.px4_constants import (
                        PX4_BASE_MODE_CUSTOM,
                        PX4_MAIN_MODE_OFFBOARD, 
                        ARM, 
                        DISARM,
                        TARGET_SYSTEM_ID,
                        SOURCE_SYSTEM_ID,
                        MAV_COMP_ID_AUTOPILOT,
                        SOURCE_COMPONENT_ID,
                        PX4_SUB_QOS,
                        CMD_SET_MODE,
                        CMD_ARM_DISARM,
                        YAW_RATE_TIMEOUT_SEC,
                        )



class OffboardControl(Node):

    """ROS interface; responsible for communicating with PX4 firmware;
    prepares for offboarding mode"""

    OFFBORDING_DURATION= 1.1
    LANDING_DURATION = 15

    def __init__(self):
        super().__init__('offboard_control')    # node name
        self.get_logger().info('Offboard Control process initiated')

        # parameters
        self.declare_parameter('auto_land', False)
        self.auto_land = self.get_parameter('auto_land').value

        self.flight_sequence = FlightSequence(
            offboarding_duration = self.OFFBORDING_DURATION,
            landing_duration = self.LANDING_DURATION,
            auto_land = self.auto_land,
        )

        self.target_position = [0.0, 0.0, -1.30] # NED convention; up is NEGATIVE in z-direction

        self.yaw_rate_radps_ned = None
        self.yaw_rate_arrival_time = None

        self.has_received_vehicle_status = False

        # publishers
        self.offboard_mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.trajectory_setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.vehicle_command_publisher = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)

        # subscribers
        self.vehicle_ack_subscriber = self.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack", self.on_vehicle_ack, PX4_SUB_QOS)
        self.vehicle_status_subscriber = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_vehicle_status, PX4_SUB_QOS)
        self.yaw_command_subscriber = self.create_subscription(DroneCommand, '/drone_command', self.on_yaw_command, 10)



        self.previous_tick_time = self.get_clock().now()

        timer_period = 0.1
        self.timer = self.create_timer(
            timer_period,
            self.send_position_cmd,
        )

        self.pending_command: int | None = None

        self.preflight_checks_pass: bool = False


    def get_px4_timestamp_us(self):
        return self.get_clock().now().nanoseconds // 1000


    def on_vehicle_status(self, msg: VehicleStatus) -> None:
        """callback to confirm px4 communication ahead of changing flightstate"""
        self.has_received_vehicle_status = True
        self.preflight_checks_pass = msg.pre_flight_checks_pass

    def publish_offboard_heartbeat(self) -> None:
        """signal for offboard position takeover"""


        msg = OffboardControlMode()
        
        msg.timestamp = self.get_px4_timestamp_us()
        msg.position = True             # we signal that the takeover will involve spatial repositioning
        
        msg.velocity = False            # these would default to False even if not explicitly stated
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False

        self.offboard_mode_publisher.publish(msg)


    def publish_trajectory_setpoint(self, position: list[float], yaw_rate_cmd_ned: float | None) -> None:

        msg = TrajectorySetpoint()

        msg.timestamp = self.get_px4_timestamp_us()
        msg.position = position

        if yaw_rate_cmd_ned is not None:
            msg.yawspeed = yaw_rate_cmd_ned

        else:
            msg.yawspeed = float('nan')


        msg.yaw = float('nan')

        self.trajectory_setpoint_publisher.publish(msg)


    def send_position_cmd(self):
        """timer callback connnecting ROS output to flight logic"""

        current_time = self.get_clock().now()
        elapsed_since_callback = (current_time - self.previous_tick_time).nanoseconds / 1e9

        self.previous_tick_time = current_time

        if self.flight_sequence.current_state == FlightState.STARTING:

            if not (
                self.has_received_vehicle_status
                and self.preflight_checks_pass
            ):
                return


        if self.yaw_rate_arrival_time is not None:
            elapsed_yaw_rate_cmd_sec = (current_time - self.yaw_rate_arrival_time).nanoseconds / 1e9
            if elapsed_yaw_rate_cmd_sec > YAW_RATE_TIMEOUT_SEC:
                self._clear_cached_yaw_rate()


        if self.flight_sequence.continue_stream_setpoint():
            self.publish_offboard_heartbeat()
            self.publish_trajectory_setpoint(position = self.target_position,
                                            yaw_rate_cmd_ned = self.yaw_rate_radps_ned)

        action = self.flight_sequence.on_timer_advancement(
            dt_seconds=elapsed_since_callback
        )

        if self.flight_sequence.current_state == FlightState.FAILED:
            self.pending_command = None

        if action is not None:
            self.execute_flight_action(action)


    def execute_flight_action(self, action: FlightAction) -> None:
        """Convert logic-layer action into PX4 command."""

        if action == FlightAction.REQUEST_OFFBOARD:
            self.pending_command = CMD_SET_MODE

            self.publish_vehicle_cmd(
                CMD_SET_MODE,
                param1=PX4_BASE_MODE_CUSTOM,
                param2=PX4_MAIN_MODE_OFFBOARD,
            )

            self.get_logger().info("Request for OFFBOARD mode sent")

        elif action == FlightAction.REQUEST_ARM:
            self.pending_command = CMD_ARM_DISARM
            self.publish_vehicle_cmd(CMD_ARM_DISARM, param1=ARM)

            self.get_logger().info("Request to ARM sent")

        elif action == FlightAction.REQUEST_LAND:
            self.pending_command = VehicleCommand.VEHICLE_CMD_NAV_LAND
            self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)

            self.get_logger().info("Request to LAND sent")


    def interpret_ack_result(self, result: int) -> AckOutcome:
        """Convert PX4 acknowledgement result into logical output."""

        if result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            return AckOutcome.ACCEPTED

        if result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            return AckOutcome.IN_PROGRESS

        if result == VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
            return AckOutcome.RETRYABLE_FAILURE

        self.get_logger().error(f"PX4 command failed with acknowledgement result: {result}")

        return AckOutcome.TERMINAL_FAILURE


    def on_vehicle_ack(self, msg: VehicleCommandAck) -> None:
        """Pass PX4 acknowledgacksements into the flight state machine."""

        self.get_logger().info(f"ACK: command={msg.command}, result={msg.result}")

        if msg.target_system != SOURCE_SYSTEM_ID or msg.target_component != SOURCE_COMPONENT_ID:
            self.get_logger().warning("Ignoring acknowledgement addressed to another source")
            return

        if self.pending_command is None or msg.command != self.pending_command:
            self.get_logger().warning(f"Ignoring unexpected acknowledgement for command {msg.command}")
            return

        outcome = self.interpret_ack_result(msg.result)

        previous_state = self.flight_sequence.current_state
        action = None

        if msg.command == CMD_SET_MODE:
            action = self.flight_sequence.on_offboard_ack(outcome=outcome)

        elif msg.command == CMD_ARM_DISARM:
            action = self.flight_sequence.on_arm_ack(outcome=outcome)

        elif msg.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            action = self.flight_sequence.on_land_ack(outcome=outcome)

        new_state = self.flight_sequence.current_state

        if outcome == AckOutcome.ACCEPTED or new_state == FlightState.FAILED:
            self.pending_command = None

        if new_state != previous_state:
            log_message = f"Flight state changed: {previous_state.name} -> {new_state.name}"

            if new_state == FlightState.FAILED:
                self.get_logger().error(log_message)
            else:
                self.get_logger().info(log_message)

        if action is not None:
            self.execute_flight_action(action)


    def publish_vehicle_cmd(self,
                            command: int,
                            *,
                            param1: float = 0.0,
                            param2: float = 0.0,
                            param3: float = 0.0,
                            param4: float = 0.0,
                            param5: float = 0.0,
                            param6: float = 0.0,
                            param7: float = 0.0,
                            ):


        timestamp_us = self.get_px4_timestamp_us()

        msg = VehicleCommand()

        msg.timestamp = timestamp_us
        msg.command = command
       
        msg.param1 = param1
        msg.param2 = param2
        msg.param3 = param3
        msg.param4 = param4
        msg.param5 = param5
        msg.param6 = param6
        msg.param7 = param7

        msg.target_system = TARGET_SYSTEM_ID
        msg.target_component = MAV_COMP_ID_AUTOPILOT
        msg.source_system = SOURCE_SYSTEM_ID
        msg.source_component = SOURCE_COMPONENT_ID

        msg.from_external = True    # command comes from offboard/external source

        self.vehicle_command_publisher.publish(msg)


    ################################## DRONE COMMAND SUB METHOD ###################################

    def on_yaw_command(self, msg: DroneCommand) -> None:
        """callback method for drone command subscriber"""
        
        if msg.yaw_mode == msg.YAW_MODE_IGNORE:
            self._clear_cached_yaw_rate()



        elif msg.yaw_mode == msg.YAW_MODE_RATE:
            self.yaw_rate_arrival_time = self.get_clock().now()
            self.yaw_rate_radps_ned = _convert_yaw_rate_enu_to_ned(msg.yaw_rate_radps_enu)


        else:
            self.get_logger().warning(f"Could not recognize valid yaw command mode: {msg.yaw_mode}")
            self._clear_cached_yaw_rate()


    def _clear_cached_yaw_rate(self) -> None:
        self.yaw_rate_radps_ned = None
        self.yaw_rate_arrival_time = None


    ################################## DRONE COMMAND SUB METHOD ###################################

def _convert_yaw_rate_enu_to_ned(rate: float) -> float:
    """ input: yaw_rate in ENU, rad/s
    output: yaw_rate in NED, rad/s"""
    return -rate









def main(args=None):
    rclpy.init(args=args)
    offboard_control = OffboardControl()

    try:
        rclpy.spin(offboard_control)

    finally:
        offboard_control.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()