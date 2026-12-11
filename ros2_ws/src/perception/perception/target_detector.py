import math

import rclpy
from rclpy.node import Node

import cv2
import numpy as np


from cv_bridge import CvBridge

from sensor_msgs.msg import Image, RegionOfInterest
from drone_interfaces.msg import TargetMeasurement, TargetLock

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from perception.perception_constants import LOST_TIMEOUT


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

        self.declare_parameter('model_path', '/opt/models/yolo11n.pt')
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('edge_margin_px', 5)    # feet closer than this to the bottom edge count as cut off
        self.min_confidence = self.get_parameter('min_confidence').value
        self.edge_margin_px = self.get_parameter('edge_margin_px').value

        from ultralytics import YOLO    # imported here so loading this file doesn't pull in torch
        self.model = YOLO(self.get_parameter('model_path').value)

        # one blank frame now: a bad model path or GPU problem fails at startup,
        # and the first real frame isn't slowed down by the GPU warming up
        detect_people(self.model, np.zeros((360, 640, 3), dtype=np.uint8), self.min_confidence)


    def on_image(self, image_msg: Image) -> None:
        """camera image in --> the chosen person's box (TargetMeasurement) and the lock out.
        /target_lock means: some usable person was seen in the last LOST_TIMEOUT seconds,
        not that it is the same person as before. ROS boundary"""

        img_rgb = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding = 'rgb8') # RGB order; opencv uses BGR
        img_time_s = Time.from_msg(image_msg.header.stamp).nanoseconds * 1e-9

        people = detect_people(self.model, img_rgb, self.min_confidence)
        usable = select_target(people, img_rgb.shape[0], self.edge_margin_px)

        if usable:
            self.last_detection_time_s = img_time_s

        lock_msg = TargetLock()
        lock_msg.header = image_msg.header
        lock_msg.target_locked = is_target_locked(current_time_s = img_time_s,
                                        last_detection_time_s = self.last_detection_time_s,
                                        timeout_s = LOST_TIMEOUT)
        self.target_lock_publisher.publish(lock_msg)

        # debug view only while someone watches it; the plain frame when nobody is usable so the view never freezes
        if self.target_annotation_publisher.get_subscription_count() > 0:
            shown = img_rgb
            for detection in usable:
                shown = draw_detection(shown, detection)
            annotated_msg = self.bridge.cv2_to_imgmsg(shown, encoding='rgb8')
            annotated_msg.header = image_msg.header
            self.target_annotation_publisher.publish(annotated_msg)

        if not usable:
            return

        measurement = TargetMeasurement()
        measurement.header = image_msg.header
        for detection in usable:
            roi = RegionOfInterest(x_offset=detection.x, y_offset=detection.y,
                                   width=detection.width, height=detection.height)
            measurement.rois.append(roi)
            measurement.confidences.append(detection.confidence)
        self.target_measurement_publisher.publish(measurement)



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


def select_target(people: list[Detection], img_height: int, edge_margin_px: int) -> list[Detection]:
    """the people the target can be chosen from: every box whose feet are in the picture, in detection order.
    only the bottom edge matters: the estimator projects the bottom-centre pixel onto the ground,
    a cut-off head changes nothing and a side-clipped person still pulls the drone's heading back.
    the estimator picks the target among them by position."""

    return [p for p in people if p.y + p.height <= img_height - edge_margin_px]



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