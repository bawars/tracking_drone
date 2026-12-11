import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from sensor_msgs.msg import CameraInfo, RegionOfInterest
from std_msgs.msg import Header
from drone_interfaces.msg import TargetMeasurement, TargetEstimate, TargetLock

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException

from geometry_msgs.msg import TransformStamped, PointStamped

from perception.target_filter import KalmanFilter
from perception.perception_constants import FRAME_ID_MAP, FRAME_ID_GROUND, TF_LOOKUP_TIMEOUT, UNKNOWN_VARIANCE, SIGMA_A, SIGMA_M, SIGMA_V


### CONSTANTS
MIN_RAY_SLOPE = 0.05        
MAX_RANGE_M = 40.0          



class TargetEstimator(Node):

    def __init__(self):
        
        super().__init__('target_estimator')

        self.declare_parameter('filter.sigma_m', SIGMA_M)
        self.declare_parameter('filter.sigma_a', SIGMA_A)
        self.declare_parameter('filter.sigma_v', SIGMA_V)
        self.declare_parameter('selection.gate_m', 1.0)            # nearest person must be this close to the prediction
        self.declare_parameter('selection.clear_margin_m', 0.7)    # and this much closer than the next person
        self.gate_m = self.get_parameter('selection.gate_m').value
        self.clear_margin_m = self.get_parameter('selection.clear_margin_m').value

        #subscribers
        self.camera_info_subscriber = self.create_subscription(msg_type = CameraInfo,
                                                                topic = '/front_camera/camera_info',
                                                                callback = self.on_camera_info,
                                                                qos_profile = qos_profile_sensor_data,
                                                                )



        self.target_measurement_subscriber = self.create_subscription(msg_type = TargetMeasurement,
                                                                        topic = '/target_measurement',
                                                                        callback = self.on_target_measurement,
                                                                        qos_profile = 10,
                                                                        )


        self.target_lock_subscriber = self.create_subscription(
                                                            msg_type = TargetLock,
                                                            topic = '/target_lock',
                                                            callback = self.on_target_lock,
                                                            qos_profile=10,
                                                            )


        #publishers
        self.target_estimate_publisher = self.create_publisher(msg_type = TargetEstimate,
                                                                topic = '/target_estimate',
                                                                qos_profile = 10,
                                                                )

    
        self.target_raw_publisher = self.create_publisher(
                                                        msg_type = PointStamped,
                                                        topic = '/debug/target_raw',
                                                        qos_profile = 10,
                                                    )


        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.fx: float | None = None
        self.fy: float | None = None
        self.cx: float | None = None
        self.cy: float | None = None


        self.target_filter = KalmanFilter(
            sigma_m=self.get_parameter('filter.sigma_m').value, 
            sigma_a=self.get_parameter('filter.sigma_a').value, 
            sigma_v=self.get_parameter('filter.sigma_v').value,
            )


    def _safe_tf_lookup(self,
                        *, 
                        target_frame: str, 
                        source_frame: str, 
                        time: Time,
                        ) -> TransformStamped | None:


        """helper method for performing transformobject lookups and guarding against None-type"""

        try:
            tf_object = self.tf_buffer.lookup_transform(
                target_frame = target_frame,
                source_frame = source_frame,
                time = time,
                timeout = Duration(seconds = TF_LOOKUP_TIMEOUT),
                )

            

        except TransformException as exc:
            self.get_logger().warning(f"TF lookup {target_frame} <-- {source_frame} failed, exception {exc}",
                                    throttle_duration_sec = 2.0)
    
            return None

        return tf_object


    def _measure_target_centre(self, roi: RegionOfInterest, header: Header) -> np.ndarray | None:

        """Helper function for mapping one person box from a TargetMeasurement msg onto the ground (map frame)"""

        img_time = Time.from_msg(header.stamp)

        if None in (self.fx, self.fy, self.cx, self.cy):
            return None


        #calculate ROI pixels (u,v)
        width = roi.width
        height = roi.height
        x_offset = roi.x_offset
        y_offset = roi.y_offset

        
        u, v = get_roi_px(width = width, height = height, x_offset = x_offset, y_offset = y_offset, x_frac = 0.5, y_frac = 1)

        # get pixel unit ray direction (frame is camera_optical_frame)
        unit_ray_direction = pixel_to_unit_ray_optical(
            u_px = u,
            v_px = v,
            fx_px = self.fx,
            fy_px = self.fy,
            cx_px = self.cx,
            cy_px = self.cy,
        )

        
        map_from_ground_tf = self._safe_tf_lookup(
                                            target_frame = FRAME_ID_MAP,
                                            source_frame = FRAME_ID_GROUND,
                                            time = Time(),
                                            )
        if map_from_ground_tf is None:
            return None
        
        ground_z_in_map = map_from_ground_tf.transform.translation.z
        plane_z = ground_z_in_map

        
        map_from_camera_tf = self._safe_tf_lookup(
                                            target_frame = FRAME_ID_MAP,
                                            source_frame = header.frame_id,
                                            time = img_time,
                                            )

        if map_from_camera_tf is None:
            return None


        camera_origin_enu = np.array([
            map_from_camera_tf.transform.translation.x,
            map_from_camera_tf.transform.translation.y,
            map_from_camera_tf.transform.translation.z,
        ])


        q = map_from_camera_tf.transform.rotation

        camera_to_map_rotation = Rotation.from_quat([
            q.x,
            q.y,
            q.z,
            q.w,
        ])

        ray_direction_enu = camera_to_map_rotation.apply(unit_ray_direction)



        foot_point_enu = intersect_ray_with_horizontal_plane(
            origin_enu = camera_origin_enu,
            direction_enu = ray_direction_enu,
            plane_z_enu = plane_z,
            )

        if foot_point_enu is None:
            return None

        # the ray hits where the person's feet touch the ground; the mission adds its own follow height
        return foot_point_enu
        

    def _build_estimate_msg(self, stamp, z) -> TargetEstimate:

        px, py = self.target_filter.position()


        est_msg = TargetEstimate()
        
        est_msg.header.frame_id = FRAME_ID_MAP
        est_msg.header.stamp = stamp
        (
        est_msg.pose_estimate.pose.position.x, 
        est_msg.pose_estimate.pose.position.y, 
        est_msg.pose_estimate.pose.position.z,
        ) = (px, py, z)


        (
        est_msg.twist_estimate.twist.linear.x,
        est_msg.twist_estimate.twist.linear.y,
        ) = self.target_filter.velocity()

        # placeholder identity quaternion
        est_msg.pose_estimate.pose.orientation.w = 1.0


        cov_matrix = UNKNOWN_VARIANCE*np.eye(6)
        
        pose_cov = cov_matrix.copy()
        pose_cov[0:2, 0:2] = self.target_filter.position_covariance()
        est_msg.pose_estimate.covariance = pose_cov.flatten()


        twist_cov = cov_matrix.copy()
        twist_cov[0:2, 0:2] = self.target_filter.velocity_covariance()
        est_msg.twist_estimate.covariance = twist_cov.flatten()

        return est_msg


    def on_camera_info(self, cam_info_msg: CameraInfo):

        self.fx = cam_info_msg.k[0]
        self.fy = cam_info_msg.k[4]
        self.cx = cam_info_msg.k[2]
        self.cy = cam_info_msg.k[5]


    def on_target_lock(self, msg: TargetLock):
        if not msg.target_locked:
            self.target_filter.reset()

    def on_target_measurement(self, measurement_msg: TargetMeasurement):
        
        img_time_s = Time.from_msg(measurement_msg.header.stamp).nanoseconds / 1e9

        # ground point of every usable person; a box that can't be projected is left out
        candidates = []
        for roi, confidence in zip(measurement_msg.rois, measurement_msg.confidences):
            foot_point_enu = self._measure_target_centre(roi = roi, header = measurement_msg.header)
            if foot_point_enu is not None:
                candidates.append((foot_point_enu, confidence))

        if not candidates:
            return

        predicted_xy = self.target_filter.predicted_position(img_time_s)

        if predicted_xy is None:
            # nothing to compare with yet (first lock or after a reset): the most confident person, as before
            target_centre_enu = max(candidates, key=lambda candidate: candidate[1])[0]
        else:
            index = select_nearest([(point[0], point[1]) for point, _ in candidates], predicted_xy,
                                   gate_m = self.gate_m, clear_margin_m = self.clear_margin_m)
            if index is None:
                return    # no clear match: the filter is not updated and no estimate goes out
            target_centre_enu = candidates[index][0]

        # saving unfiltered measurement for debugging
        target_raw = PointStamped()
        target_raw.header.stamp = measurement_msg.header.stamp
        target_raw.header.frame_id = FRAME_ID_MAP
        target_raw.point.x = target_centre_enu[0]
        target_raw.point.y = target_centre_enu[1]
        target_raw.point.z = target_centre_enu[2]

        self.target_raw_publisher.publish(target_raw)

        if not self.target_filter.update(
            mx = target_centre_enu[0],
            my = target_centre_enu[1],
            t = img_time_s,
        ):
            return


        est_msg = self._build_estimate_msg(stamp = measurement_msg.header.stamp, z = target_centre_enu[2])
        self.target_estimate_publisher.publish(est_msg)
        
        



def get_roi_px(
    *,
    width: float, 
    height: float, 
    x_offset: float, 
    y_offset: float,
    x_frac: float,
    y_frac: float,
    ) -> tuple[float, float]:
    """Note that x--> right is positive, y down is positionve. --->
                                                               |
    return is (u,v) : horizontal, vertical                       """
    # u, v = (x_offset + width/2, y_offset + height/2)

    return (x_offset + width*x_frac, y_offset + height*y_frac)




def pixel_to_unit_ray_optical(
    *,
    u_px: float,
    v_px: float,
    fx_px: float,
    fy_px: float,
    cx_px: float,
    cy_px: float,
) -> np.ndarray:
    """NOTE: frame is camera_optical_frame"""
    ray = np.array(
        [
        (u_px - cx_px) / fx_px, # divide offset by focal length to get a relationship b/w pixel offset distance and forward distance
        (v_px - cy_px) / fy_px,
        1.0,
        ],
        dtype=float)

    return ray / np.linalg.norm(ray)



def intersect_ray_with_horizontal_plane(
    *,
    origin_enu: np.ndarray,
    direction_enu: np.ndarray,
    plane_z_enu: float,
) -> np.ndarray | None:

    """ monocular ray-plane
    function adds teh assumption of our target point laying at a known height; we then find where our viewing ray
    intersects with this plane at this z-point. Allows us to go from a 2D point to an (estimated) 3D point.

    Input: origin_enu: 3D ENU point
            direction_enu: viewing direction, 2D ENU, from pixel_to_unit_ray_optical
            plane_z_enu: target assumption being at a specified height (this is that height's plane)
            
    Output: returns a 3D ENU point""" 

    direction_z = direction_enu[2]

    if abs(direction_z) < MIN_RAY_SLOPE:
        return None


    distance_along_ray = (
        plane_z_enu - origin_enu[2]
    ) / direction_z


    if distance_along_ray <= 0.0:
        return None

    if distance_along_ray >= MAX_RANGE_M:
        return None


    return origin_enu + distance_along_ray * direction_enu



def select_nearest(
    candidates_xy: list[tuple[float, float]],
    predicted_xy: tuple[float, float],
    *,
    gate_m: float,
    clear_margin_m: float,
) -> int | None:
    """index of the candidate nearest the predicted target position, None when the nearest is outside
    gate_m or not at least clear_margin_m closer than the runner-up.
    the runner-up counts even outside the gate: someone just past it still makes the match unclear."""

    distances = sorted(
        (float(np.hypot(x - predicted_xy[0], y - predicted_xy[1])), index)
        for index, (x, y) in enumerate(candidates_xy)
        if np.isfinite(x) and np.isfinite(y)
    )

    if not distances:
        return None

    best_m, best_index = distances[0]

    if best_m > gate_m:
        return None

    if len(distances) > 1 and distances[1][0] - best_m < clear_margin_m:
        return None

    return best_index




def main(args=None):

    rclpy.init(args=args)
    target_estimator = TargetEstimator()
    
    executor = MultiThreadedExecutor()
    executor.add_node(target_estimator)

    try:
        executor.spin()

    finally:
        target_estimator.destroy_node()
        rclpy.shutdown()



if __name__ == '__main__':
    main()