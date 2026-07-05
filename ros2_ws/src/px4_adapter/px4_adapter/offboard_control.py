import rclpy
from rclpy.node import Node


from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck

from enum import Enum, auto

from px4_adapter.px4_constants import (
                        PX4_BASE_MODE_CUSTOM,
                        PX4_MAIN_MODE_OFFBOARD, 
                        ARM, 
                        DISARM,
                        TARGET_SYSTEM_ID,
                        SOURCE_SYSTEM_ID,
                        MAV_COMP_ID_AUTOPILOT,
                        SOURCE_COMPONENT_ID,
                        PX4_SUB_QOS
                        )



class FlightState(Enum):
    """class for enumerating the flight states ahead of, during and post-offboarding"""
    STARTING = auto()
    OFFBOARD = auto()
    LANDING = auto()


class OffboardControl(Node):
    """ This node is responsible for preparing the PX4 firmware to hand over control to external machine"""


    ACTIVATION_COUNT = 10
    LANDING_COUNT = 100

    def __init__(self):
        super().__init__('offboard_control')    # node name
        self.get_logger().info('Offboard Control process initiated')


        timer_period = 0.1
        self.create_timer(timer_period, self.send_position_cmd)

        # publishers
        self.offboard_mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.trajectory_setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.vehicle_command_pub_ = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)

        # subscribers
        self.vehicle_ack_subscriber = self.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack", self.on_vehicle_ack, PX4_SUB_QOS)

        self.offboarding_counter = 0
        self.landing_counter = 0

        self.target_position = [0.0, 0.0, -5.0]
        
        self.state = FlightState.STARTING


    def get_timestamp_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def publish_offboard_heartbeat(self) -> None:
        """method for sending continous offboard message; signaling readiness for external takeover"""

        timestamp_us = self.get_timestamp_us()

        msg = OffboardControlMode()
        msg.timestamp = timestamp_us
        msg.position = True             # we signal that the takeover will involve spatial repositioning
        
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False

        self.offboard_mode_publisher.publish(msg)


    def publish_position_setpoint(self, position: list[float]):

        msg = TrajectorySetpoint()

        msg.timestamp = self.get_timestamp_us()
        msg.position = position
        
        self.trajectory_setpoint_publisher.publish(msg)


    def send_position_cmd(self):
        
        if self.state == FlightState.LANDING:
            return

        self.publish_offboard_heartbeat()   # send heartbeat signal for external takeover
        self.publish_position_setpoint(self.target_position)


        if self.state == FlightState.STARTING and self.offboarding_counter >= self.ACTIVATION_COUNT:
            self.initiate_offboard_mode()
            self.arm()

        if self.offboarding_counter < self.ACTIVATION_COUNT:
            self.offboarding_counter = self.offboarding_counter + 1


        if self.state == FlightState.OFFBOARD and self.landing_counter >= self.LANDING_COUNT:
            self.land()

        if self.landing_counter < self.LANDING_COUNT:
                self.landing_counter += 1






    def initiate_offboard_mode(self) -> None:

        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1 = PX4_BASE_MODE_CUSTOM, param2 = PX4_MAIN_MODE_OFFBOARD)
        self.get_logger().info('Switching to offboard mode')
        self.state = FlightState.OFFBOARD


    def arm(self):
        """send command to engage arming"""
        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1 = ARM) 
        self.get_logger().info('Armament command sent')

    def land(self):
        """send command to initiate (auto/on-board) landing"""
        self.state = FlightState.LANDING
        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info("Command sent to Disengange OFFBOARD mode, engage auto LANDING mode")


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


        timestamp_us = self.get_timestamp_us()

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

        self.vehicle_command_pub_.publish(msg)



    def on_vehicle_ack(self, msg):
        """method for logging vehicle command acknowledgement"""
        self.get_logger().info(f"ACK: command = {msg.command}, result={msg.result}")


def main(args=None):
    rclpy.init(args=args)
    offboard_control = OffboardControl()

    try:
        rclpy.spin(offboard_control)

    finally:
        offboard_control.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
