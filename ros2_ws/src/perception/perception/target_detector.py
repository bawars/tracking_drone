import math

import rclpy
from rclpy.node import Node

import cv2
import numpy as np


from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from drone_interfaces.msg import TargetMeasurement, TargetLock
from rcl_interfaces.msg import SetParametersResult

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from perception.perception_constants import H_DEFAULT, S_DEFAULT, V_DEFAULT, H_LIMITS, SV_LIMITS, H_LOW, H_HIGH, S_LOW, S_HIGH, V_LOW, V_HIGH, LOST_TIMEOUT


from typing import NamedTuple, TYPE_CHECKING

if TYPE_CHECKING:   # only for the type hint; the node loads the model itself
    from ultralytics import YOLO


class Detection(NamedTuple):
    x: int
    y: int
    width: int
    height: int
    confidence: float


class TargetDetector(Node):

    def __init__(self):

        super().__init__("target_detector") # node name
    
        # subscribers
        self.image_subscriber = self.create_subscription(msg_type=Image, 
        topic='/front_camera/image_raw', 
        callback=self.on_image, 
        qos_profile = qos_profile_sensor_data)    # msg type, topic name, subcr. policy


        #publishers
        self.target_measurement_publisher = self.create_publisher(TargetMeasurement, 
                                                                '/target_measurement', 
                                                                10)
        self.target_annotation_publisher = self.create_publisher(Image,
                                                                '/target_detector/image_annotated',
                                                                10)
        
        self.target_lock_publisher = self.create_publisher(msg_type = TargetLock,
                                                        topic = '/target_lock',
                                                        qos_profile = 10)
        
        self.last_detection_time_s: float | None = None    # sim time seconds of last unclipped detection. None = never seen


        self.bridge = CvBridge()    # opencv - ros bridge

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
            raise ValueError(f"Invalid startup HSV parameters: {self._hsv_config}")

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

        if not self._valid_hsv_config(candidate_config):
            return SetParametersResult(successful = False, reason = "HSV configuration invalid")

        self._hsv_config = candidate_config
        self._build_hsv_arrays()      

        return SetParametersResult(successful=True)


    def _valid_hsv_config(self, config: dict) -> None:
        """helper to validate hsv configs at startup and runtime"""

        return (
            H_LIMITS[0] <= config[H_LOW] <= config[H_HIGH] <= H_LIMITS[1]
            and
            SV_LIMITS[0] <= config[S_LOW] <= config[S_HIGH] <= SV_LIMITS[1]
            and
            SV_LIMITS[0] <= config[V_LOW] <= config[V_HIGH] <= SV_LIMITS[1]
            )



    def on_image(self, image_msg: Image) -> None:
        """callback method for subscribing to camera image and publishing it 
        as TargetMeasurement along with annotated image.

        pixel in --> ROI + confidence + annotation out;
        ROS boundary"""

        img_rgb = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding = 'rgb8') # convert msg to array    # notice, RGB order. opencv has BGR order
                
        img_time_s = Time.from_msg(image_msg.header.stamp).nanoseconds * 1e-9


        detection = detect(
            img_rgb= img_rgb,
            lower_hsv = self._lb_hsv,
            upper_hsv = self._ub_hsv,
        )
        
        # save last valid detection time (target fully in frame)
        if detection is not None:
            self.last_detection_time_s = img_time_s 
        
        # initiate msg to stream if target is locked onto or not
        lock_msg = TargetLock()
        lock_msg.header = image_msg.header
        
        # stamp if target is locked onto or not (True or False)
        lock_msg.target_locked = is_target_locked(current_time_s = img_time_s, 
                                        last_detection_time_s = self.last_detection_time_s, 
                                        timeout_s = LOST_TIMEOUT)

        self.target_lock_publisher.publish(lock_msg)

            
        if detection is None:
            self.get_logger().debug("No target detected")
            return

        annotated_rgb = draw_detection(img_rgb, detection)
        annotated_msg = self.bridge.cv2_to_imgmsg(annotated_rgb, encoding='rgb8')

        annotated_msg.header = image_msg.header

        measurement = TargetMeasurement()
        
        measurement.header = image_msg.header
        measurement.roi.x_offset = detection.x
        measurement.roi.y_offset = detection.y
        measurement.roi.width = detection.width
        measurement.roi.height = detection.height
        measurement.confidence = detection.confidence 

        self.target_measurement_publisher.publish(measurement)
        self.target_annotation_publisher.publish(annotated_msg)





def detect(
    img_rgb: np.ndarray,
    lower_hsv: np.ndarray,
    upper_hsv: np.ndarray,
    ) -> Detection | None:
    """standalone function for detecting target ROI and confidence"""


    img_hsv = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2HSV)  # turn rbg into hsv

    mask = cv2.inRange(img_hsv, lower_hsv, upper_hsv) # apply mask to objects in our defined hsv_span (hsv arrays)

    contours, _ = cv2.findContours(image = mask, mode = cv2.RETR_EXTERNAL, method = cv2.CHAIN_APPROX_SIMPLE) # returns a list of all distinct contours (and 2nd output _ is image topology)

    if not contours:
        return None

    max_contour = max(contours, key=cv2.contourArea)   # sort contours by cv2 method contourArea, grab maximal one
    x,y,w,h = cv2.boundingRect(max_contour)     # highlight ROI; x,y offsets + width and height

    img_height, img_width = img_rgb.shape[:2]    # image dimensions 

    # check if box touches any frame edges (i.e. fully in frame or not)
    if (
        x == 0
        or y == 0
        or x + w == img_width
        or y + h == img_height
        ):
        return None



    contour_area = cv2.contourArea(max_contour)
    box_area = w*h
    confidence = float(contour_area / box_area)    # TEMPORARY confidence proxy; not final 

    return Detection(x = x, y=y, width = w, height = h, confidence = confidence)



def detect_people(model: "YOLO", img_rgb: np.ndarray, min_confidence: float) -> list[Detection]:
    """Return person detections that pass the model's confidence threshold, as whole-pixel boxes in the original image."""
    
    img_bgr = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)   # YOLO wants OpenCV's BGR order
    result = model.predict(img_bgr, classes=[0], conf=min_confidence, verbose=False)[0]   # COCO class 0 = person

    img_height, img_width = img_rgb.shape[:2]
    people = []

    for corners, confidence in zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist()):
        if not all(math.isfinite(value) for value in (*corners, confidence)):
            continue

        left, top, right, bottom = corners
        left, right = min(max(left, 0.0), img_width), min(max(right, 0.0), img_width)    # clip to the image
        top, bottom = min(max(top, 0.0), img_height), min(max(bottom, 0.0), img_height)

        x, y = round(left), round(top)
        width, height = round(right) - x, round(bottom) - y
        if width <= 0 or height <= 0:
            continue

        people.append(Detection(x=x, y=y, width=width, height=height, confidence=float(confidence)))

    return people


def select_target(people: list[Detection], img_height: int, edge_margin_px: int) -> Detection | None:
    """the one person to follow: the most confident box whose feet are in the picture. None if there is none.
    only the bottom edge matters: the estimator projects the bottom-centre pixel onto the ground,
    a cut-off head changes nothing and a side-clipped person still pulls the drone's heading back."""

    usable = [p for p in people if p.y + p.height <= img_height - edge_margin_px]

    if not usable:
        return None

    return max(usable, key=lambda p: p.confidence)



def draw_detection(
    img_rgb: np.ndarray,
    detection: Detection,
    ) -> np.ndarray:

    annotated = img_rgb.copy()  # openCV drawings modify original img --> make copy

    pt1 = (detection.x, detection.y)

    pt2 = (
        detection.x + detection.width,
        detection.y + detection.height)


    cv2.rectangle(annotated, pt1, pt2, (0, 255,0), 2)

    return annotated



def is_target_locked(current_time_s: float, last_detection_time_s: float | None, timeout_s: float) -> bool:
    """helper function for determining if target is locked, base on a timeout deadline"""
    if last_detection_time_s is None:
        return False

    return (current_time_s - last_detection_time_s) <= timeout_s    # return True or False by default.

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