import rclpy
import math

from rclpy.node import Node

from drone_interfaces.msg import TargetMeasurement, DroneCommand
from sensor_msgs.msg import CameraInfo





def get_centre_error(target_center, frame_center) -> float:
    return (target_center - frame_center)


def get_bearing(pixel_error, focal_length):
    # focal length is what converts an angle into pixels
    return math.atan(pixel_error / focal_length) # returns bearing angle

def get_yaw_rate(k: float, bearing: float) -> float:
    return -k*bearing


class TrackingController(Node):
    """node for reading a target measurement, 
    and outputting a controll command to center/follow target"""


    def __init__(self):

        super().__init__('tracking_controller') # node name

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


        self.frame_center_x = None 
        self.focal_length = None



    def measurement_callback(self, measurement_msg: TargetMeasurement):
        
        if self.frame_center_x is None:
            return  # guard against camera info msg (center) not yet having arrived

        # # self.on_camera_info()   # sets frame center and focal length from camera

        target_center = measurement_msg.roi.x_offset + measurement_msg.roi.width/2 
        px_error = get_centre_error(target_center, self.frame_center_x)
        # self.get_logger().info(f"center error is: {error}")
        

        bearing_error = get_bearing(pixel_error=px_error, focal_length=self.focal_length)

        yaw_rate = get_yaw_rate(k=0.5, bearing = bearing_error)

        msg = DroneCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frameid = "map" #hardcoded
        msg.use_position = True
        msg.use_velocity = True
        msg.use_acceleration = True
        msg.yaw_mode = msg.YAW_MODE_RATE
        msg.yaw_rate = yaw_rate

        self.drone_command_publisher.publish(msg)




    def on_camera_info(self, cam_info_msg: CameraInfo):
        self.frame_center_x = cam_info_msg.k[2]  # we "cache" the camera len's center x-value
        self.focal_length = cam_info_msg.k[0]    # focal length
    







def main(args=None):

    rclpy.init(args=args)
    tracking_controller = TrackingController()

    try:
        rclpy.spin(tracking_controller)

    finally:
        tracking_controller .destroy_node()
        rclpy.shutdown()



if __name__ == '__main__':
    main()