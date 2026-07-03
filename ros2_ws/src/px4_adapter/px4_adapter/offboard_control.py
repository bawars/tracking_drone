import rclpy
import numpy as np
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

class OffboardControl(Node):
    """ This node is responsible for preparing the PX4 firmware to hand over control to external machine"""

    def __init__(self):
        super().__init__('offboard_control')    # node name
        self.get_logger().info('Offboard Control process initiated')

        timer_period = 0.1
        self.create_timer(timer_period, self.send_position_cmd)

        # publishers
        self.offboard_mode_pub_ = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.traj_setpoint_pub_ = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.vehicle_command_pub_ = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)

        self.offboarding_counter = 0
        self.landing_counter = 0

        self.target_position = [0.0, 0.0, -5.0]
        
        self.state = "STARTING"

    def get_timestamp_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def send_position_cmd(self):
        
        if self.state == "LANDING":
            return

        timestamp_us = self.get_timestamp_us()

        msg = OffboardControlMode()
        msg.timestamp = timestamp_us
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False

        pos_msg = TrajectorySetpoint()
        pos_msg.timestamp = timestamp_us
        pos_msg.position = self.target_position

        self.offboard_mode_pub_.publish(msg)
        self.traj_setpoint_pub_.publish(pos_msg)

        if self.offboarding_counter == 10:
            self.initiate_offboard_mode()
            self.arm()


        if self.offboarding_counter < 11:
            self.offboarding_counter = self.offboarding_counter + 1

        if self.landing_counter == 100:
            self.land()

        if self.landing_counter < 100:
            self.landing_counter += 1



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

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1

        msg.from_external = True    # command comes from offboard/external source

        self.vehicle_command_pub_.publish(msg)


    def initiate_offboard_mode(self) -> None:
        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1 = 1.0, param2 = 6.0)
        self.get_logger().info('Switching to offboard mode')
        self.state = "OFFBOARD"

    def arm(self):
        """send command to engage arming"""
        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1 = 1.0) 
        self.get_logger().info('Armament command sent')

    def land(self):
        """send command to initiate (auto/on-board) landing"""
        self.state = "LANDING"
        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info("Command sent to Disengange OFFBOARD mode, engage auto LANDING mode")

            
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
