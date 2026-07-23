import rclpy
import math

from rclpy.node import Node

from drone_interfaces.msg import TargetMeasurement, DroneCommand
from sensor_msgs.msg import CameraInfo

from control.control_constants import YAW_GAIN, FRAME_ID_MAP



def get_centre_error(target_center_x_px, frame_center) -> float:
    return (target_center_x_px - frame_center)


def get_bearing(pixel_error, focal_length):
    # focal length is what converts an angle into pixels
    return math.atan(pixel_error / focal_length) # returns bearing angle

def get_yaw_rate(yaw_gain: float, bearing: float) -> float:
    return -yaw_gain*bearing


class TrackingController(Node):
    """node for reading a target measurement, 
    and outputting a controll command to center/follow target"""


    def __init__(self):

        super().__init__('tracking_controller') # node name



        self.declare_parameter('yaw_gain', YAW_GAIN)
        self.yaw_gain = self.get_parameter('yaw_gain').value

        if self.yaw_gain <= 0:
            raise ValueError(f"ERROR: Yaw gain: {self.yaw_gain} is non-positive")


        # subscribers
        self.target_measurement_subscriber = self.create_subscription(msg_type = TargetMeasurement,
                                                                        topic = '/target_measurement',
                                                                        callback = self.measurement_callback,
                                                                        qos_profile = 10,
                                                                        )

        self.camera_info_subscriber = self.create_subscription(
            msg_type = CameraInfo,
            topic = '/front_camera/camera_info',
            callback = self.on_camera_info,
            qos_profile = 10,
        )

        # publishers
        self.drone_command_publisher = self.create_publisher(
            msg_type = DroneCommand,
            topic = '/drone_command',
            qos_profile = 10,
        )

        self.principal_point_x_px = None 
        self.focal_length_px = None




    def measurement_callback(self, measurement_msg: TargetMeasurement):
        
        if None in (self.principal_point_x_px, self.focal_length_px):
            return  # guard against required cmaera info not having been initialized (yet)


        target_center_x_px = measurement_msg.roi.x_offset + measurement_msg.roi.width/2 
        centering_error_px = get_centre_error(target_center_x_px, self.principal_point_x_px)
        # self.get_logger().info(f"center error is: {error}")
        

        bearing_error_rad = get_bearing(pixel_error=centering_error_px, focal_length=self.focal_length_px)

        yaw_rate_radps = get_yaw_rate(yaw_gain=self.yaw_gain, bearing = bearing_error_rad)

        msg = DroneCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = FRAME_ID_MAP
        
        msg.use_position = False
        msg.use_velocity = False
        msg.use_acceleration = False
        
        msg.yaw_mode = msg.YAW_MODE_RATE
        msg.yaw_rate_radps_enu = yaw_rate_radps

        self.get_logger().debug(f"YAW_RATE IS: {yaw_rate_radps}")

        self.drone_command_publisher.publish(msg)




    def on_camera_info(self, cam_info_msg: CameraInfo):
        self.principal_point_x_px = cam_info_msg.k[2]  # we "cache" the camera len's center x-value
        self.focal_length_px = cam_info_msg.k[0]    # focal length
    







def main(args=None):

    rclpy.init(args=args)
    tracking_controller = TrackingController()

    try:
        rclpy.spin(tracking_controller)

    finally:
        tracking_controller.destroy_node()
        rclpy.shutdown()



if __name__ == '__main__':
    main()