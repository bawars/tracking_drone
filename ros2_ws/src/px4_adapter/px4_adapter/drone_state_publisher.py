import rclpy
from rclpy.node import Node

from collections.abc import Sequence

from scipy.spatial.transform import Rotation

from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude
from px4_adapter.px4_constants import PX4_SUB_QOS, MAX_SAMPLE_DIFF_US, FRAME_ID_MAP, FRAME_ID_BASE_LINK
from drone_interfaces.msg import DroneState
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from tf2_ros.transform_broadcaster import TransformBroadcaster




 



class DroneStatePublisher(Node):

    def __init__(self):

        super().__init__('drone_state')

        #subscribers
        self.px4_ned_position_subscriber = self.create_subscription(msg_type = VehicleLocalPosition, 
                                                                        topic = "/fmu/out/vehicle_local_position_v1",
                                                                        callback = self.on_vehicle_position,
                                                                        qos_profile = PX4_SUB_QOS,
                                                                        )

        self.px4_frd_attitude_subscriber = self.create_subscription(msg_type = VehicleAttitude,
                                                                    topic = '/fmu/out/vehicle_attitude',
                                                                    callback = self.on_vehicle_attitude,
                                                                    qos_profile = PX4_SUB_QOS,
                                                                    )


        self.latest_quat_flu_to_enu: tuple[float, float, float, float] | None = None
        self.latest_quat_flu_to_enu_timestamp_us: int | None = None



        # publishers
        self.drone_state_publisher = self.create_publisher(msg_type = DroneState,
                                                            topic = "/drone_state",
                                                            qos_profile = 10,
                                                            )


        self.tf_broadcaster = TransformBroadcaster(self)

    def on_vehicle_position(self, msg: VehicleLocalPosition):
        """callback function for VehicleLocalPosition subscription
        NOTE: PX4 returns position in *NED* FORMAT! We convert it into enu for our dronestate"""

        if not msg.xy_valid or not msg.z_valid:
            self.get_logger().error(f"Invalid xy_/z_ NED values; function returning...")
            return
        
        if not msg.v_xy_valid or not msg.v_z_valid:
            self.get_logger().error(f"Invalid v_xy/v_z NED values; function returning...")
            return
            

        if (self.latest_quat_flu_to_enu is None 
            or self.latest_quat_flu_to_enu_timestamp_us is None):
            return

        if abs(msg.timestamp_sample - self.latest_quat_flu_to_enu_timestamp_us) > MAX_SAMPLE_DIFF_US:
            return

        drone_position_enu = _convert_ned_to_enu_vector3(msg.x, msg.y, msg.z)
        drone_velocity_enu = _convert_ned_to_enu_vector3(msg.vx, msg.vy, msg.vz)
        timestamp = _convert_timestamp_us_to_ros_time(msg.timestamp_sample)

        drone_state_msg = DroneState()
        drone_state_msg.header.frame_id = FRAME_ID_MAP  # FRAME_ID is our local ENU world frame, from PX4 local estimator origin
        drone_state_msg.header.stamp = timestamp


        (drone_state_msg.pose.position.x, 
        drone_state_msg.pose.position.y,
        drone_state_msg.pose.position.z) = drone_position_enu
        
        (drone_state_msg.pose.orientation.x, 
        drone_state_msg.pose.orientation.y, 
        drone_state_msg.pose.orientation.z, 
        drone_state_msg.pose.orientation.w) = self.latest_quat_flu_to_enu

        (drone_state_msg.velocity.x,
        drone_state_msg.velocity.y,
        drone_state_msg.velocity.z) = drone_velocity_enu


        self.drone_state_publisher.publish(drone_state_msg)


        # tf2 transform publishing/broadcasting
        tfs = TransformStamped()
        tfs.header.stamp = timestamp
        tfs.header.frame_id = FRAME_ID_MAP  # parent
        tfs.child_frame_id = FRAME_ID_BASE_LINK    # NOTE: hard coded

        (
        tfs.transform.translation.x, 
        tfs.transform.translation.y, 
        tfs.transform.translation.z
        ) = drone_position_enu

        (
            tfs.transform.rotation.x,
            tfs.transform.rotation.y,
            tfs.transform.rotation.z,
            tfs.transform.rotation.w,
        ) = self.latest_quat_flu_to_enu

        self.tf_broadcaster.sendTransform(tfs)








    def on_vehicle_attitude(self, msg: VehicleAttitude):
        """callback for vehicle attitude subcription;
        input:  q representing FRD → NED
        output: q representing FLU → ENU """

        self.latest_quat_flu_to_enu = _convert_attitude_frd_ned_to_flu_enu(msg.q)
        self.latest_quat_flu_to_enu_timestamp_us = msg.timestamp_sample




    


def _convert_timestamp_us_to_ros_time(px4_timestamp_us: int) -> Time:
    seconds, remaining_us = divmod(px4_timestamp_us, 1_000_000)

    ros_time = Time()
    ros_time.sec = seconds
    ros_time.nanosec = remaining_us * 1_000

    return ros_time    



def _convert_ned_to_enu_vector3(
    x1_ned: float,
    x2_ned: float,
    x3_ned: float,
) -> tuple[float, float, float]:
    # NED: [north, east, down]; ENU: [east, north, up]
    return (x2_ned, x1_ned, -x3_ned)



def _convert_attitude_frd_ned_to_flu_enu(quat: Sequence[float]) -> tuple[float, float, float, float]:
    """converter helper function:
    input: PX4 quaternion (w,x,y,z); FRD->NED
    output: ROS quaternion; (x,y,z,w); FLU->ENU"""
    
    w, x, y, z = quat

    rotation_frd_to_ned = Rotation.from_quat([x, y, z, w])
    rotation_flu_to_frd = Rotation.from_euler("x", 180, degrees=True)

    rotation_ned_to_enu = Rotation.from_matrix([
        [0, 1,  0],
        [1, 0,  0],
        [0, 0, -1],
    ])

    rotation_flu_to_enu = (
        rotation_ned_to_enu * rotation_frd_to_ned * rotation_flu_to_frd
        )
    
    return tuple(rotation_flu_to_enu.as_quat())


def main(args=None):
    rclpy.init(args=args)

    drone_state_publisher = DroneStatePublisher()

    try:
        rclpy.spin(drone_state_publisher)

    finally:
        drone_state_publisher.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()