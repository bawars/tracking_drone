import rclpy
from rclpy.node import Node
import math


from px4_msgs.msg import (OffboardControlMode, 
                            TrajectorySetpoint, 
                            VehicleCommand, 
                            VehicleCommandAck,
                            VehicleStatus,
                            VehicleLocalPosition,
                        )

from drone_interfaces.msg import DroneCommand, DroneReadiness

from px4_adapter.domain.flight_sequence import (
    FlightAction,
    FlightSequence,
    FlightState,
    AckOutcome,
    FlightSequenceConfig,
)
from px4_adapter.domain.frames import (
    enu_to_ned, 
    yaw_enu_to_ned, 
    yaw_rate_enu_to_ned
)

from px4_adapter.domain.setpoints import(
    SetpointConfig,
    SettleTolerance,
)

from px4_adapter.px4.protocol import (
                        PX4_BASE_MODE_CUSTOM,
                        PX4_MAIN_MODE_OFFBOARD, 
                        ARM, 
                        TARGET_SYSTEM_ID,
                        SOURCE_SYSTEM_ID,
                        MAV_COMP_ID_AUTOPILOT,
                        SOURCE_COMPONENT_ID,
                        PX4_SUB_QOS,
                        CMD_SET_MODE,
                        CMD_ARM_DISARM,
                        TOPIC_OFFBOARD_CONTROL_MODE,
                        TOPIC_TRAJECTORY_SETPOINT,
                        TOPIC_VEHICLE_COMMAND,
                        TOPIC_VEHICLE_COMMAND_ACK,
                        TOPIC_VEHICLE_STATUS,
                        TOPIC_VEHICLE_LOCAL_POSITION,
                        )






class OffboardControl(Node):

    """ROS interface; responsible for communicating with PX4 firmware;
    prepares for offboarding mode"""
    # Heartbeat/setpoint rate to PX4. PX4 drops offboard mode if this stream
    # stops for ~0.5 s.

    HEARTBEAT_PERIOD_S = 0.1
    
    def __init__(self):
        super().__init__('offboard_control')    # node name
        self.get_logger().info('Offboard Control process initiated')

        self.setpoint_config = SetpointConfig()
        self.settle_tolerance = SettleTolerance()
        self.latest_commanded_position_ned = self.setpoint_config.initial_position_ned

        # parameters
        self.declare_parameter('auto_land', False)
        self.auto_land = self.get_parameter('auto_land').value

        self.flight_sequence = FlightSequence(
            config = FlightSequenceConfig(auto_land=self.auto_land)
        )

        
        self.drone_position_ned = None
        self.drone_velocity_ned = None

##########################################################
        self.active_yaw_mode: int = DroneCommand.YAW_MODE_IGNORE

        self.yaw_rate_radps_ned = None
        self.yaw_rate_arrival_time = None

        self.yaw_rad_ned = None
##########################################################

        self.has_received_vehicle_status = False

        # publishers
        self.offboard_mode_publisher = self.create_publisher(OffboardControlMode, TOPIC_OFFBOARD_CONTROL_MODE, 10)
        self.trajectory_setpoint_publisher = self.create_publisher(TrajectorySetpoint, TOPIC_TRAJECTORY_SETPOINT, 10)
        self.vehicle_command_publisher = self.create_publisher(VehicleCommand, TOPIC_VEHICLE_COMMAND, 10)

        self.drone_readiness_publisher = self.create_publisher(msg_type = DroneReadiness, topic="/drone_readiness", qos_profile=10)

        # subscribers
        self.vehicle_ack_subscriber = self.create_subscription(msg_type=VehicleCommandAck, topic=TOPIC_VEHICLE_COMMAND_ACK, callback = self.on_vehicle_ack, qos_profile = PX4_SUB_QOS)
        self.vehicle_status_subscriber = self.create_subscription(msg_type=VehicleStatus, topic=TOPIC_VEHICLE_STATUS, callback = self.on_vehicle_status, qos_profile = PX4_SUB_QOS)
        self.drone_command_subscriber = self.create_subscription(msg_type=DroneCommand, topic='/drone_command', callback = self.on_drone_command, qos_profile = 10)
        
        self.drone_position_subscriber = self.create_subscription(msg_type = VehicleLocalPosition, 
                                                                        topic = TOPIC_VEHICLE_LOCAL_POSITION,
                                                                        callback = self.on_drone_position,
                                                                        qos_profile = PX4_SUB_QOS,
                                                                        )


        self.previous_tick_time = self.get_clock().now()

        self.timer = self.create_timer(
            self.HEARTBEAT_PERIOD_S,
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


    def publish_trajectory_setpoint(self, position: tuple[float, float, float]) -> None:

        msg = TrajectorySetpoint()

        msg.timestamp = self.get_px4_timestamp_us()
        msg.position = position


        if self.active_yaw_mode == DroneCommand.YAW_MODE_ANGLE:
            msg.yaw = self.yaw_rad_ned
            msg.yawspeed = float('nan')

        elif self.active_yaw_mode == DroneCommand.YAW_MODE_RATE:
            msg.yaw = float('nan')
            msg.yawspeed = self.yaw_rate_radps_ned


        else:
            msg.yaw = float('nan')
            msg.yawspeed = float('nan')


        self.trajectory_setpoint_publisher.publish(msg)


    def send_position_cmd(self):
        """timer callback connnecting ROS output to flight logic"""

        current_time = self.get_clock().now()
        elapsed_since_callback = (current_time - self.previous_tick_time).nanoseconds / 1e9

        self.previous_tick_time = current_time
        
        readiness_msg = DroneReadiness()
        readiness_msg.header.stamp = current_time.to_msg()
        readiness_msg.ready_for_commands = self.flight_sequence.accepts_commands()
        self.drone_readiness_publisher.publish(readiness_msg)

    
        if self.flight_sequence.current_state == FlightState.STARTING:

            if not (
                self.has_received_vehicle_status
                and self.preflight_checks_pass
            ):
                return


        if self.yaw_rate_arrival_time is not None:
            elapsed_yaw_rate_cmd_sec = (current_time - self.yaw_rate_arrival_time).nanoseconds / 1e9
            if elapsed_yaw_rate_cmd_sec > self.setpoint_config.yaw_rate_timeout_s:
                self.active_yaw_mode = DroneCommand.YAW_MODE_IGNORE
                self._clear_cached_yaw_rate()


        if self.flight_sequence.continue_stream_setpoint():
            self.publish_offboard_heartbeat()
            self.publish_trajectory_setpoint(position = self.latest_commanded_position_ned)

        at_setpoint = self._is_at_setpoint()

        previous_state = self.flight_sequence.current_state

        action = self.flight_sequence.on_timer_advancement(
            dt_seconds=elapsed_since_callback,
            at_setpoint = at_setpoint,
        )
        # log any eventual state changes
        self._log_state_change(previous_state, self.flight_sequence.current_state)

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
        
        action = self.flight_sequence.on_ack(outcome)


        new_state = self.flight_sequence.current_state

        if outcome == AckOutcome.ACCEPTED or new_state == FlightState.FAILED:
            self.pending_command = None

        self._log_state_change(previous_state, new_state)

        if action is not None:
            self.execute_flight_action(action)



    def _log_state_change(self, previous: FlightState, new: FlightState) -> None:
        """Log a flight state change; FAILED is logged as an error."""
        if new == previous:
            return
        message = f"Flight state changed: {previous.name} -> {new.name}"
        if new == FlightState.FAILED:
            self.get_logger().error(message)
        else:
            self.get_logger().info(message)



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


### NOTE:  PLAN TO EXTRACT HELPERS / SOME METHODS INTO PKG LEVEL HELPER FILE #################################3

    ################################## DRONE STATE SUB CALLBACK method ###################################

    def on_drone_position(self, msg: VehicleLocalPosition):
        """callback method on the drone's position state to ensure we are in a proper adequate position to start following control commands"""

        if not msg.xy_valid or not msg.z_valid:
            self.get_logger().error(f"Invalid xy_/z_ NED values; function returning...", throttle_duration_sec = 2.0)
            self.drone_position_ned = None
            return
        
        if not msg.v_xy_valid or not msg.v_z_valid:
            self.get_logger().error(f"Invalid v_xy/v_z NED values; function returning...", throttle_duration_sec = 2.0)
            self.drone_velocity_ned = None
            return

        self.drone_position_ned = [msg.x, msg.y, msg.z]
        self.drone_velocity_ned = [msg.vx, msg.vy, msg.vz]


    def _is_at_setpoint(self):
        
        if self.drone_position_ned is None or self.drone_velocity_ned is None:
            return False

        position_error = math.dist(self.drone_position_ned, self.latest_commanded_position_ned)
        speed = math.hypot(*self.drone_velocity_ned)

        if position_error < self.settle_tolerance.position_m and speed < self.settle_tolerance.speed_mps:
            return True

        else:
            return False
        




    ################################## DRONE COMMAND SUB METHOD ###################################
    


    def on_drone_command(self, msg: DroneCommand) -> None:
        """callback method for drone command subscriber"""
        
        if not self.flight_sequence.accepts_commands():
            return

        if msg.use_position is True:
            p = msg.position_cmd
            self.latest_commanded_position_ned = enu_to_ned((p.x, p.y, p.z))



        if msg.yaw_mode == msg.YAW_MODE_IGNORE:
            self.active_yaw_mode = msg.YAW_MODE_IGNORE
            self._clear_cached_yaw_rate()



        elif msg.yaw_mode == msg.YAW_MODE_RATE:
            self.active_yaw_mode = msg.YAW_MODE_RATE
            self.yaw_rate_arrival_time = self.get_clock().now()
            self.yaw_rate_radps_ned = yaw_rate_enu_to_ned(msg.yaw_rate_radps_enu)


        elif msg.yaw_mode == msg.YAW_MODE_ANGLE:
            self.active_yaw_mode = msg.YAW_MODE_ANGLE
            self.yaw_rad_ned = yaw_enu_to_ned(msg.yaw_rad_enu)


        else:
            self.get_logger().warning(f"Could not recognize valid yaw command mode: {msg.yaw_mode}")
            self.active_yaw_mode = DroneCommand.YAW_MODE_IGNORE
            self._clear_cached_yaw_rate()






    def _clear_cached_yaw_rate(self) -> None:
        self.yaw_rate_radps_ned = None
        self.yaw_rate_arrival_time = None




################################## DRONE state SUB METHOD ###################################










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