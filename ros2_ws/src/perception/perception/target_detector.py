import rclpy
from rclpy.node import Node

import cv2
import numpy as np


from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from drone_interfaces.msg import TargetMeasurement

from rclpy.qos import qos_profile_sensor_data



#temp constants we will move to separate file
h_low, h_high = 0, 10
s_low, s_high = 150, 255
v_low, v_high = 50, 255


lb_hsv = np.array([h_low, s_low, v_low])
ub_hsv = np.array([h_high, s_high, v_high])


class TargetDetector(Node):

    def __init__(self):

        super().__init__("target_detector") # node name
    
        # subscribe to imgs
        self.image_subscriber = self.create_subscription(msg_type=Image, 
        topic='/front_camera/image_raw', 
        callback=self.on_image, 
        qos_profile = qos_profile_sensor_data)    # msg type, topic name, subcr. policy


        #target_meas. publisher

        self.target_measurement_publisher = self.create_publisher(TargetMeasurement, 
                                                                '/target_measurement', 
                                                                10)


        
        self.bridge = CvBridge()    # opencv - ros bridge


        self._frame_saved = False # memory flag

        self._frame_count = 0


    def on_image(self, image_msg: Image) -> None:



        img = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding = 'rgb8') # convert msg to array    # notice, RGB order. opencv has BGR order

        img_bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) #convert RBG array into HSV for more robust detection and tracking
        
        img_hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV) #convert RBG array into HSV for more robust detection and tracking

        red_mask = cv2.inRange(img_hsv, lb_hsv, ub_hsv) # returns a binary (black/white) mask for objects in our defined hsv-span


        self.get_logger().info(f"red pixels: {cv2.countNonZero(red_mask)}")
        cv2.imwrite('/ros2_ws/.misc/raw.png', img_bgr)
        
        contours, _ = cv2.findContours(image = red_mask, mode = cv2.RETR_EXTERNAL, method = cv2.CHAIN_APPROX_SIMPLE)   # returns a list of all distinct boudnaries (=contours) in red_mask, and hierarchy (image topology)

        if not contours:
            self.get_logger().info("No contours found")
            return



     
        max_contour = max(contours, key=cv2.contourArea)    # return only the biggest contour
        x,y,w,h = cv2.boundingRect(max_contour)                 # compute ^ the smallest uprigt rectangle enclosing our contour in full, save its edge points/dimensions

        pt1 = (x,y)
        pt2 = (x+w, y+h)
        
        cv2.rectangle(img_bgr, pt1, pt2, (0,255,0), 2)

        self._frame_count += 1

        if self._frame_count % 120 == 0:
            cv2.imwrite('/ros2_ws/.misc/annotated.png', img_bgr)





        if not self._frame_saved:
            img_save = cv2.imwrite('/ros2_ws/.misc/saved_img.png', img_bgr)
            # img_save = cv2.imwrite('/ros2_ws/.misc/red_img.png', red_mask)

            if img_save:
                self._frame_saved = True
            else:
                self.get_logger().warning("save failed")


        # self.get_logger().info(f'array dimensions: {image.shape}')

        measurement = TargetMeasurement()

        measurement.header = image_msg.header
        measurement.roi.x_offset = x
        measurement.roi.y_offset = y
        measurement.roi.width = w
        measurement.roi.height = h

        fill_ratio = cv2.contourArea(max_contour) / (w*h)

        measurement.confidence = float(fill_ratio)    #placeholder

        self.target_measurement_publisher.publish(measurement)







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