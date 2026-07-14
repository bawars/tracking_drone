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
                        PX4_SUB_QOS,
                        CMD_SET_MODE,
                        CMD_ARM_DISARM,
                        CMD_ACCEPTED,
                        CMD_DENIED,
                        )




class FlightState(Enum):
    """class for enumerating the flight states ahead of, during and post-offboarding"""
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



class FlightSequence:
    """Class for a fligt states; current state, branching/conditional logic, ROS-independent"""
    def __init__(self, *, offboarding_endcount: int = 10, landing_endcount: int = 100, auto_land: bool = False):

        self.current_state = FlightState.STARTING
        self.offboarding_endcount = offboarding_endcount
        self.landing_endcount = landing_endcount
        self.auto_land = auto_land

        self.offboarding_counter = 0
        self.landing_counter = 0

    
    def continue_stream_setpoint(self) -> Bool:
        """if True --> continue streaming setpoint position"""
        return self.current_state not in (FlightState.LANDING, FlightState.FAILED)

    
    def on_timer_advancement(self) -> FlightAction | None:
        """advance the sequence given current f lightstate"""

        if self.current_state == FlightState.STARTING:
            self.offboarding_counter += 1


            if self.offboarding_counter >= self.offboarding_endcount:
                 self.current_state = FlightState.AWAITING_OFFBOARD_ACK
                 return FlightAction.REQUEST_OFFBOARD


        elif self.current_state == FlightState.OFFBOARD_ACTIVE:
            if not self.auto_land:
                return None

            self.landing_counter += 1

            if self.landing_counter >= self.landing_endcount:
                self.current_state = FlightState.LANDING
                return FlightAction.REQUEST_LAND


        return None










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



        self.target_position = [0.0, 0.0, -5.0] # NED convention; up is NEGATIVE in z-direction
        
        self.state = FlightState.STARTING
        self.ack_results = {}

        self.declare_parameter('auto_land', False)
        self.auto_land = self.get_parameter('auto_land').value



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
        msg.yaw = float('nan') # temp
        
        self.trajectory_setpoint_publisher.publish(msg)


    def send_position_cmd(self):
        
        if self.state in (FlightState.LANDING, FlightState.FAILED):
            return

        
        self.publish_offboard_heartbeat()   # send heartbeat signal for external takeover
        self.publish_position_setpoint(self.target_position)
        

        if self.state == FlightState.STARTING and self.offboarding_counter >= self.ACTIVATION_COUNT:
            self.initiate_offboard_mode()
            return


        elif self.state == FlightState.AWAITING_OFFBOARD_ACK:
    

            ack_mode = self.ack_results.get(CMD_SET_MODE, None)

            if ack_mode is None:
                return

            elif ack_mode == CMD_ACCEPTED:   # request to offboard has been accepted
                self.get_logger().info("Request to OFFBOARD accepted")
                self.arm()
                return

            elif ack_mode == CMD_DENIED: # request to offboard has been DENIED by plant
                self.get_logger().error("Request to OFFBOARD denied")
                self.state = FlightState.FAILED
                return

            else:
                self.get_logger().error("Request to OFFBOARD encountered error")
                self.state = FlightState.FAILED
                return



        elif self.state == FlightState.AWAITING_ARM_ACK:


            ack_arming = self.ack_results.get(CMD_ARM_DISARM, None)

            if ack_arming is None:
                return

            elif ack_arming == CMD_ACCEPTED:
                self.get_logger().info("Request to ARM accepted")
                self.state = FlightState.OFFBOARD_ACTIVE
                return

            elif ack_arming == CMD_DENIED:
                self.get_logger().error("Request to ARM denied")
                self.state = FlightState.FAILED
                return


            else:
                self.get_logger().error("Request to ARM encountered error")
                self.state = FlightState.FAILED
                return



        elif self.state == FlightState.OFFBOARD_ACTIVE:

            if not self.auto_land:
                return  # continue to hover

            if self.landing_counter >= self.LANDING_COUNT:
                self.land()

            else:
                self.landing_counter += 1

            return



        
    
        if self.offboarding_counter < self.ACTIVATION_COUNT:
            self.offboarding_counter = self.offboarding_counter + 1
            return





    def initiate_offboard_mode(self) -> None:

        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1 = PX4_BASE_MODE_CUSTOM, param2 = PX4_MAIN_MODE_OFFBOARD)
        self.get_logger().info('Request for OFFBOARD mode initiated')
        self.state = FlightState.AWAITING_OFFBOARD_ACK



    def arm(self):
        """send command to engage arming"""
        self.publish_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1 = ARM) 
        self.get_logger().info('Request to ARM sent')
        self.state = FlightState.AWAITING_ARM_ACK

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
        self.ack_results[msg.command] = msg.result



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
