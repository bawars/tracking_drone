import rclpy
from rclpy.node import Node
from rclpy.time import Time


from geometry_msgs.msg import Point
from builtin_interfaces.msg import Time as TimeMsg

from drone_interfaces.msg import TargetEstimate, DroneCommand, DroneState, DroneReadiness
from control.control_constants import FRAME_ID_MAP
from control.geometry import get_yaw, get_standoff_point_xy, get_unit_direction


#Temprorary Constans

STANDOFF = 4.0 #m
MAX_TIMESTAMP_DIFFERENCE_NS = 100_000_000





class ApproachingController(Node):


    def __init__(self):
        
        super().__init__('approaching_controller')



        #subscriptions
        self.target_esimate_subscriber = self.create_subscription(
                                                            msg_type = TargetEstimate,
                                                            topic = '/target_estimate',
                                                            callback = self.on_target_estimate,
                                                            qos_profile = 10,
                                                        )
        
        self.drone_state_subscriber = self.create_subscription(
                                                        msg_type = DroneState,
                                                        topic = '/drone_state',
                                                        callback = self.on_drone_state,
                                                        qos_profile = 10,        
                                                        )


        self.drone_readiness_subscriber = self.create_subscription(
            msg_type = DroneReadiness,
            topic = '/drone_readiness',
            callback = self.on_drone_readiness,
            qos_profile = 10,
        )


        # publishers
        self.drone_command_publisher = self.create_publisher(
                                                            msg_type = DroneCommand,
                                                            topic = '/drone_command',
                                                            qos_profile = 10,
                                                        )



        self.command_timer = self.create_timer(0.1, self.on_command_timer) # timer for issuing drone commands

        self.latest_drone_position: Point | None = None
        self.latest_drone_timestamp: TimeMsg | None = None
        
        self.is_drone_ready: bool = False


        self.latest_target: tuple[float, float, float] | None = None




    def _validate_drone_state(self, target_timestamp: TimeMsg) -> bool:

        if (
            self.latest_drone_position is None
            or self.latest_drone_timestamp is None
        ):
            return False

        target_time_ns = Time.from_msg(target_timestamp).nanoseconds
        drone_time_ns = Time.from_msg(self.latest_drone_timestamp).nanoseconds

        timestamp_difference_ns = abs(target_time_ns - drone_time_ns)

        return timestamp_difference_ns <= MAX_TIMESTAMP_DIFFERENCE_NS


    def on_drone_state(self, msg: DroneState):
        """callback method for topic drone_state, in frame_id MAP"""
        
        self.latest_drone_position = msg.pose.position
        self.latest_drone_timestamp = msg.header.stamp


    def on_drone_readiness(self, msg: DroneReadiness):
        """callback to assess drone readiness for control commands. bool which is True or False"""
        self.is_drone_ready = msg.ready_for_commands


    def on_command_timer(self):
        """callback for issuing drone commands on a timer basis; while target is lost, drone issues latest command"""
        
        if self.latest_drone_position is None:
            return

        if self.is_drone_ready is False:
            return


        if self.latest_target is None:
            return

        tx, ty, tz = self.latest_target



        dx, dy, dz = (
                        self.latest_drone_position.x,
                        self.latest_drone_position.y,
                        self.latest_drone_position.z,
                    )



        vx = tx - dx
        vy = ty - dy

        
        direction = get_unit_direction(vx, vy)

        if direction is None:
            self.get_logger().warning(f"direction is small (r_distance ~ 0, bailing on direction distace)")
            return

        standoff_x, standoff_y = get_standoff_point_xy(
                                            target_x = tx, 
                                            target_y = ty, 
                                            unit_direction = direction, 
                                            standoff_distance = STANDOFF,
                                            )

        standoff_z = tz

        yaw = get_yaw(vy, vx)

        timestamp = self.get_clock().now().to_msg()

        drone_cmd = DroneCommand()

        drone_cmd.header.stamp = timestamp
        drone_cmd.header.frame_id = FRAME_ID_MAP
        
        drone_cmd.use_position = True
        drone_cmd.position_cmd.x = standoff_x
        drone_cmd.position_cmd.y = standoff_y
        drone_cmd.position_cmd.z = standoff_z

        drone_cmd.yaw_mode = drone_cmd.YAW_MODE_ANGLE
        drone_cmd.yaw_rad_enu = yaw

        self.drone_command_publisher.publish(drone_cmd)


    def on_target_estimate(self, msg: TargetEstimate):
        """callback method for target_estimate subcription"""


        timestamp = msg.header.stamp

        if not self._validate_drone_state(timestamp):
            return

        if not self.is_drone_ready:
            return




        # target estimate coordinates, frame_id MAP
        # we gather the target's ESTIMATED coordinates
        tx, ty, tz = (
                        msg.pose_estimate.pose.position.x,
                        msg.pose_estimate.pose.position.y,
                        msg.pose_estimate.pose.position.z,
                    )


        self.latest_target = (tx, ty, tz)
        

        

    


    

    



def main(args=None):

    rclpy.init(args=args)
    approaching_controller = ApproachingController()
    try:
        rclpy.spin(approaching_controller)

    finally:
        approaching_controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()