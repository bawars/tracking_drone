import rclpy
from rclpy.node import Node

import cv2
import numpy as np


from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from drone_interfaces.msg import TargetMeasurement
from rcl_interfaces.msg import SetParametersResult

from rclpy.qos import qos_profile_sensor_data

from perception.perception_constants import H_DEFAULT, S_DEFAULT, V_DEFAULT, H_LIMITS, SV_LIMITS, H_LOW, H_HIGH, S_LOW, S_HIGH, V_LOW, V_HIGH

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

        #hsv threshold values
        self.declare_parameter(H_LOW, H_DEFAULT[0]) # h
        self.declare_parameter(H_HIGH, H_DEFAULT[1])

        self.declare_parameter(S_LOW, S_DEFAULT[0]) # s
        self.declare_parameter(S_HIGH, S_DEFAULT[1])

        self.declare_parameter(V_LOW, V_DEFAULT[0]) # v
        self.declare_parameter(V_HIGH, V_DEFAULT[1])


        self._hsv_config = {
            H_LOW:  self.get_parameter(H_LOW).value,
            H_HIGH: self.get_parameter(H_HIGH).value,
            S_LOW: self.get_parameter(S_LOW).value,
            S_HIGH: self.get_parameter(S_HIGH).value,
            V_LOW: self.get_parameter(V_LOW).value,
            V_HIGH:  self.get_parameter(V_HIGH).value
        }
        
        # validate initial hsv config
        if not self._valid_hsv_config(self._hsv_config):
            raise ValueError(f"Invalid startup HSV parametrers: {self._hsv_config}")

        # if hsv config valid, --> build lb, ub arrays
        self._build_hsv_arrays()

        self.add_on_set_parameters_callback(self.on_parameter_change)
        

    def _build_hsv_arrays(self) -> None:

        self._lb_hsv = np.array(
            [
            self._hsv_config[H_LOW],
            self._hsv_config[S_LOW],
            self._hsv_config[V_LOW],
            ])


        self._ub_hsv = np.array(
            [
            self._hsv_config[H_HIGH],
            self._hsv_config[S_HIGH],
            self._hsv_config[V_HIGH],
            ])




    def on_parameter_change(self, proposed_parameters) -> SetParametersResult:

        candidate_config = self._hsv_config.copy()

        for param in proposed_parameters:

            if param.name in candidate_config:
                candidate_config[param.name] = param.value

        if not self._valid_hsv_config():
            return SetParametersResult(successful = False, reason = "HSV configuration invalid")

        self._hsv_config = candidate_config
        self._build_hsv_arrays()      

        return SetParametersResult(successful=True)


    def _valid_hsv_config(self, config: dict):
        """helper to validate hsv configs at startup and runtime"""

        return (
            H_LIMITS[0] <= config[H_LOW] <= config[H_HIGH] <= H_LIMITS[1]
            and
            SV_LIMITS[0] <= config[S_LOW] <= config[S_HIGH] <= SV_LIMITS[1]
            and
            SV_LIMITS[0] <= config[V_LOW] <= config[V_HIGH] <= SV_LIMITS[1]
            )



    def on_image(self, image_msg: Image) -> None:
        """callback method for reading/subscribing to camera image and publishing it as TargetMeasurement.
        Involves target detection via HSV-threshold and masking and applies a boundary rectangle"""

        img = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding = 'rgb8') # convert msg to array    # notice, RGB order. opencv has BGR order

        img_bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) #convert RBG array into HSV for more robust detection and tracking
        
        img_hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV) #convert RBG array into HSV for more robust detection and tracking

        red_mask = cv2.inRange(img_hsv, self._lb_hsv, self._ub_hsv) # returns a binary (black/white) mask for objects in our defined hsv-span

        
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

        if self._frame_count % 48 == 0:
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