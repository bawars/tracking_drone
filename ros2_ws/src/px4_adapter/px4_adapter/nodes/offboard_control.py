import rclpy
from rclpy.node import Node


from px4_msgs.msg import (
                            OffboardControlMode, 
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

from px4_adapter.domain.setpoints import(
    SetpointConfig,
    SettleTolerance,
    is_at_setpoint,
    SetpointManager,
    SetpointCommand,
    YawMode,
)

from px4_adapter.px4.protocol import (
                        PX4_SUB_QOS,
                        TOPIC_OFFBOARD_CONTROL_MODE,
                        TOPIC_TRAJECTORY_SETPOINT,
                        TOPIC_VEHICLE_COMMAND,
                        TOPIC_VEHICLE_COMMAND_ACK,
                        TOPIC_VEHICLE_STATUS,
                        TOPIC_VEHICLE_LOCAL_POSITION,
                        )

from px4_adapter.px4.messages import (
    build_command,
    is_addressed_to_us,
    is_answer_to,
    ack_outcome,
    read_local_position,
    LocalPositionNed,
    build_heartbeat,
    build_trajectory_setpoint,
)

from px4_adapter.domain.frames import FRAME_ID_MAP
from px4_adapter.nodes.params import declare_config
from std_srvs.srv import Trigger




# DroneCommand's yaw-mode numbers -> our YawMode
_YAW_MODES = {
    DroneCommand.YAW_MODE_IGNORE: YawMode.IGNORE,
    DroneCommand.YAW_MODE_ANGLE: YawMode.ANGLE,
    DroneCommand.YAW_MODE_RATE: YawMode.RATE,
}



class OffboardControl(Node):

    """ROS interface; responsible for communicating with PX4 firmware;
    prepares for offboarding mode"""
    # Heartbeat/setpoint rate to PX4. PX4 drops offboard mode if this stream
    # stops for ~0.5 s.

    HEARTBEAT_PERIOD_S = 0.1
    
    def __init__(self):
        super().__init__('offboard_control')    # node name
        self.get_logger().info('Offboard Control process initiated')

        # settings: one ROS parameter per config field (see nodes/params.py)
        self.setpoints = SetpointManager(declare_config(self, "setpoint", SetpointConfig))
        self.settle_tolerance = declare_config(self, "settle", SettleTolerance)
        self.flight_sequence = FlightSequence(
            config=declare_config(self, "flight_sequence", FlightSequenceConfig)
        )


        
        self.latest_local_position: LocalPositionNed | None = None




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


        # services
        self.landing_service = self.create_service(
                                                    srv_type = Trigger,
                                                    srv_name = '/land',
                                                    callback = self.on_land_request
                                                )


        self.previous_tick_time = self.get_clock().now()

        self.timer = self.create_timer(
            self.HEARTBEAT_PERIOD_S,
            self.send_position_cmd,
        )

        self.preflight_checks_pass: bool = False


    def get_px4_timestamp_us(self):
        return self.get_clock().now().nanoseconds // 1000


    def on_vehicle_status(self, msg: VehicleStatus) -> None:
        """Remember whether PX4's preflight checks pass"""
        self.preflight_checks_pass = msg.pre_flight_checks_pass



    def send_position_cmd(self):
        """timer callback connnecting ROS output to flight logic"""

        current_time = self.get_clock().now()
        elapsed_since_callback = (current_time - self.previous_tick_time).nanoseconds / 1e9

        self.previous_tick_time = current_time
        
        readiness_msg = DroneReadiness()
        readiness_msg.header.stamp = current_time.to_msg()
        readiness_msg.ready_for_commands = self.flight_sequence.accepts_commands()
        self.drone_readiness_publisher.publish(readiness_msg)

        setpoint = self.setpoints.tick(now_s=current_time.nanoseconds / 1e9)

        if self.flight_sequence.continue_stream_setpoint():
            timestamp_us = self.get_px4_timestamp_us()
            self.offboard_mode_publisher.publish(build_heartbeat(timestamp_us))
            self.trajectory_setpoint_publisher.publish(
                build_trajectory_setpoint(setpoint, timestamp_us)
            )



        at_setpoint = self._is_at_setpoint()

        previous_state = self.flight_sequence.current_state

        action = self.flight_sequence.on_timer_advancement(
            dt_seconds = elapsed_since_callback,
            preflight_ok = self.preflight_checks_pass,
            at_setpoint = at_setpoint,
        )

        # log any eventual state changes
        self._log_state_change(previous_state, self.flight_sequence.current_state)


        if action is not None:
            self.execute_flight_action(action)


    def execute_flight_action(self, action: FlightAction) -> None:
        """Send a flight-sequence request to PX4"""
        msg = build_command(action, self.get_px4_timestamp_us())
        self.vehicle_command_publisher.publish(msg)
        self.get_logger().info(f"Sent {action.name} to PX4")



    def on_vehicle_ack(self, msg: VehicleCommandAck) -> None:
        """Pass PX4's answers into the flight sequence"""

        self.get_logger().info(f"ACK: command={msg.command}, result={msg.result}")

        if not is_addressed_to_us(msg):
            self.get_logger().warning("Ignoring acknowledgement addressed to another source")
            return

        if not is_answer_to(msg, self.flight_sequence.awaited_action):
            self.get_logger().warning(f"Ignoring unexpected acknowledgement for command {msg.command}")
            return

        outcome = ack_outcome(msg.result)
        if outcome == AckOutcome.TERMINAL_FAILURE:
            self.get_logger().error(f"PX4 rejected command {msg.command} with result {msg.result}")

        previous_state = self.flight_sequence.current_state
        action = self.flight_sequence.on_ack(outcome)
        self._log_state_change(previous_state, self.flight_sequence.current_state)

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




### NOTE:  PLAN TO EXTRACT HELPERS / SOME METHODS INTO PKG LEVEL HELPER FILE #################################3

    ################################## DRONE STATE SUB CALLBACK method ###################################

    def on_drone_position(self, msg: VehicleLocalPosition):
        """Keep the latest valid position/velocity (None while PX4 marks them invalid)."""
        self.latest_local_position = read_local_position(msg)
        if self.latest_local_position is None:
            self.get_logger().error("Invalid position/velocity from PX4", throttle_duration_sec=2.0)



    def _is_at_setpoint(self):
        
        reading = self.latest_local_position
        if reading is None:
            return False

        return is_at_setpoint(
            position = reading.position,
            velocity = reading.velocity,
            target = self.setpoints.current.position,
            tolerance = self.settle_tolerance
        )


    def on_drone_command(self, msg: DroneCommand) -> None:
        """Pass a controller command on to the setpoint manager."""
        if not self.flight_sequence.accepts_commands():
            return


        if msg.header.frame_id != FRAME_ID_MAP:
            self.get_logger().warning(
                f"Ignoring command in frame '{msg.header.frame_id}', expected '{FRAME_ID_MAP}'",
                throttle_duration_sec=2.0,
            )
            return

        yaw_mode = _YAW_MODES.get(msg.yaw_mode)
        if yaw_mode is None:
            self.get_logger().warning(
                f"Could not recognize valid yaw command mode: {msg.yaw_mode}",
                throttle_duration_sec=2.0,
            )
            return

        if msg.use_position:
            p = msg.position_cmd
            position_enu = (p.x, p.y, p.z)
        else:
            position_enu = None

        if msg.use_velocity:
            v = msg.velocity_cmd
            velocity_enu = (v.x, v.y, v.z)
        else:
            velocity_enu = None

        command = SetpointCommand(
            position_enu=position_enu,
            velocity_enu=velocity_enu,
            yaw_mode=yaw_mode,
            yaw_rad_enu=msg.yaw_rad_enu,
            yaw_rate_radps_enu=msg.yaw_rate_radps_enu,
        )
        accepted = self.setpoints.apply(command, now_s=self.get_clock().now().nanoseconds / 1e9)
        if not accepted:
            self.get_logger().warning("Ignoring command with NaN or infinite values", throttle_duration_sec=2.0)



    def on_land_request(self, request, response):
        """Service callback for /land: ask PX4 to land where the drone is now (only while hovering)."""

        previous = self.flight_sequence.current_state
        action = self.flight_sequence.request_land()
        self._log_state_change(previous, self.flight_sequence.current_state)

        if action is None:
            response.success = False
            response.message = f"cannot land in state:{self.flight_sequence.current_state.name}"
            return response

        self.execute_flight_action(action)

        response.success = True
        response.message = "landing requested"
        return response
        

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