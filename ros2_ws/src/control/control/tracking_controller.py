import rclpy

from rclpy.node import Node

from drone_interfaces.msg import TargetMeasurement, DroneCommand
from sensor_msgs.msg import CameraInfo





def get_centre_error(target_center, frame_center) -> float:
    return (target_center - frame_center)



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
            callback = self.center_camera_callback,
            qos_profile = 10,
        )



        self.frame_center_x = None 



    def measurement_callback(self, measurement_msg: TargetMeasurement):
        
        if self.frame_center_x is None:
            return  # guard against camera info msg (center) not yet having arrived

        target_center = measurement_msg.roi.x_offset + measurement_msg.roi.width/2 
        error = get_centre_error(target_center, self.frame_center_x)
        self.get_logger().info(f"center error is: {error}")




    def center_camera_callback(self, cam_info_msg: CameraInfo):


        self.frame_center_x = cam_info_msg.k[2]  # we "cache" the camera len's center x-value
        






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