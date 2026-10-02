import rclpy
from rclpy.node import Node


from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude
from px4_adapter.px4.protocol import PX4_SUB_QOS, TOPIC_VEHICLE_LOCAL_POSITION, TOPIC_VEHICLE_ATTITUDE
from px4_adapter.domain.frames import (
    ned_to_enu, 
    attitude_frd_ned_to_flu_enu, 
    FRAME_ID_MAP,
    FRAME_ID_BASE_LINK,
    FRAME_ID_GROUND,
)
from px4_adapter.px4.messages import read_local_position, read_attitude_xyzw, px4_time_to_ros

from drone_interfaces.msg import DroneState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster



MAX_SAMPLE_DIFF_US = 50_000   # max gap between position and attitude samples (50 ms)
 


class DroneStatePublisher(Node):

    def __init__(self):

        super().__init__('drone_state')

        #subscribers
        self.px4_ned_position_subscriber = self.create_subscription(msg_type = VehicleLocalPosition, 
                                                                        topic = TOPIC_VEHICLE_LOCAL_POSITION,
                                                                        callback = self.on_vehicle_position,
                                                                        qos_profile = PX4_SUB_QOS,
                                                                        )

        self.px4_frd_attitude_subscriber = self.create_subscription(msg_type = VehicleAttitude,
                                                                    topic = TOPIC_VEHICLE_ATTITUDE,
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
        self.ground_tf_broadcaster = StaticTransformBroadcaster(self)

        self._last_ref_alt = None   # works as resest for static transform map -> ground
    

    def _maybe_update_ground_frame(self, msg: VehicleLocalPosition):
        """method for guarding against invalid msg vals and updating our ground frame"""

        if not (msg.z_valid and msg.z_global):
            return

        if self._last_ref_alt == msg.ref_alt:   # all good if equal
            return


        tf_ground = TransformStamped()
        tf_ground.header.stamp = px4_time_to_ros(msg.timestamp_sample)
        tf_ground.header.frame_id = FRAME_ID_MAP
        tf_ground.child_frame_id = FRAME_ID_GROUND

        (
        tf_ground.transform.translation.x,
        tf_ground.transform.translation.y,
        tf_ground.transform.translation.z,
        ) = (0.0, 0.0, -msg.ref_alt)

        tf_ground.transform.rotation.w = 1.0

        self.ground_tf_broadcaster.sendTransform(tf_ground)

        self._last_ref_alt = msg.ref_alt


    def on_vehicle_position(self, msg: VehicleLocalPosition):
        """callback function for VehicleLocalPosition subscription
        NOTE: PX4 returns position in *NED* FORMAT! We convert it into enu for our dronestate"""

        timestamp = px4_time_to_ros(msg.timestamp_sample)

        self._maybe_update_ground_frame(msg)

        reading = read_local_position(msg)
        if reading is None:
            self.get_logger().error("Invalid position/velocity from PX4", throttle_duration_sec=2.0)
            return

            

        if (self.latest_quat_flu_to_enu is None 
            or self.latest_quat_flu_to_enu_timestamp_us is None):
            self.get_logger().warning("No attitude from PX4 yet; not publishing drone state",
                                      throttle_duration_sec=2.0)
            return

        sample_gap_us = abs(msg.timestamp_sample - self.latest_quat_flu_to_enu_timestamp_us)
        if sample_gap_us > MAX_SAMPLE_DIFF_US:
            self.get_logger().warning(
                f"Position and attitude samples {sample_gap_us / 1000:.0f} ms apart "
                f"(max {MAX_SAMPLE_DIFF_US / 1000:.0f} ms); dropping this sample",
                throttle_duration_sec=2.0,
            )
            return

            
        
        drone_position_enu = ned_to_enu(reading.position)
        drone_velocity_enu = ned_to_enu(reading.velocity)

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


        # tf2 transform publishing/broadcasting drone sate
        map_to_base_link = TransformStamped()
        map_to_base_link.header.stamp = timestamp
        map_to_base_link.header.frame_id = FRAME_ID_MAP  # parent
        map_to_base_link.child_frame_id = FRAME_ID_BASE_LINK    # child

        (
        map_to_base_link.transform.translation.x, 
        map_to_base_link.transform.translation.y, 
        map_to_base_link.transform.translation.z
        ) = drone_position_enu

        (
            map_to_base_link.transform.rotation.x,
            map_to_base_link.transform.rotation.y,
            map_to_base_link.transform.rotation.z,
            map_to_base_link.transform.rotation.w,
        ) = self.latest_quat_flu_to_enu

        self.tf_broadcaster.sendTransform(map_to_base_link)








    def on_vehicle_attitude(self, msg: VehicleAttitude):
        """callback for vehicle attitude subcription;
        input:  q representing FRD → NED
        output: q representing FLU → ENU """

        self.latest_quat_flu_to_enu = attitude_frd_ned_to_flu_enu(read_attitude_xyzw(msg))
        self.latest_quat_flu_to_enu_timestamp_us = msg.timestamp_sample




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