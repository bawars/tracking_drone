import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from drone_interfaces.msg import TargetMeasurement

from rclpy.qos import qos_profile_sensor_data


class TargetDetector(Node):

    def __init__(self):

        super().__init__("target_detector") # node name
    
        # subscribe to imgs
        self.image_subscriber = self.create_subscription(msg_type=Image, 
        topic='/front_camera/image_raw', 
        callback=self.on_image, 
        qos_profile = qos_profile_sensor_data)    # msg type, topic name, subcr. policy




    def on_image(self, image_msg):

        self.get_logger().info("callback on_image is firing")
        self.get_logger().info(
                                f"stamp={image_msg.header.stamp.sec}.{image_msg.header.stamp.nanosec}, "
                                f"frame={image_msg.header.frame_id}, "
                                f"size={image_msg.width}x{image_msg.height}, "
                                f"encoding={image_msg.encoding}, "
                                f"data_len={len(image_msg.data)}"
                            )





def main(args=None):

    rclpy.init(args=args)
    target_detector=TargetDetector()

    try:
        rclpy.spin(target_detector)

    finally:
        target_detector.destroy_node()
        rclpy.shutdown()




if __name__=='__main__':
    main()