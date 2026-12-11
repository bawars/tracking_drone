import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from rclpy.task import Future
from std_srvs.srv import Trigger

from drone_interfaces.msg import TargetLock, TrackingState, TargetEstimate, DroneState, DroneReadiness, DroneCommand
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point


from enum import IntEnum

from control.control_constants import FRAME_ID_MAP, MAX_TIMESTAMP_DIFFERENCE_NS
from control.geometry import get_yaw, get_standoff_point_xy, get_unit_direction, limit_step, follow_standoff_m

class Mode(IntEnum):
    SEARCHING = TrackingState.SEARCHING
    TRACKING = TrackingState.TRACKING
    LOST = TrackingState.LOST
    GOING_HOME = TrackingState.GOING_HOME
    LANDING = TrackingState.LANDING




class MissionController(Node):

    def __init__(self):

        super().__init__('mission_controller')


        self.declare_parameter('min_lock_s', 0.8)
        self.declare_parameter('give_up_s', 3.0)
        self.declare_parameter('search_rate_dps', 20.0)
        self.declare_parameter('max_step_m', 2.0)
        self.declare_parameter('home_radius_m', 0.3)
        self.declare_parameter('land_max_speed_mps', 0.2)
        self.declare_parameter('stale_after_s', 0.5)

        #retrieve param vars
        self.min_lock_s = self.get_parameter('min_lock_s').value
        self.give_up_s = self.get_parameter('give_up_s').value
        self.search_rate_radps = math.radians(self.get_parameter('search_rate_dps').value)
        self.max_step_m = self.get_parameter('max_step_m').value
        self.full_turn_s = 360.0 / self.get_parameter('search_rate_dps').value
        self.home_radius_m = self.get_parameter('home_radius_m').value
        self.land_max_speed_mps = self.get_parameter('land_max_speed_mps').value
        self.stale_after_s = self.get_parameter('stale_after_s').value

        # fly follow_height_m above the person's feet, far enough back to look down at them
        # at view_angle_deg; equal to the camera tilt puts the feet mid-frame
        self.declare_parameter('follow_height_m', 3.0)
        self.declare_parameter('view_angle_deg', 30.0)
        self.follow_height_m = self.get_parameter('follow_height_m').value
        self.standoff_m = follow_standoff_m(
            self.follow_height_m,
            math.radians(self.get_parameter('view_angle_deg').value),
        )

        # send the person's estimated velocity with the position so PX4 keeps pace instead of trailing it
        self.declare_parameter('velocity_feedforward', False)
        self.velocity_feedforward = self.get_parameter('velocity_feedforward').value


        self.home_position: tuple[float, float, float] | None = None
        self.search_started_at_s: float | None = None

        

        self.latest_drone_position: Point | None = None
        self.latest_drone_timestamp: TimeMsg | None = None
        self.latest_drone_speed_mps: float = math.inf   # horizontal; inf until the first drone state, so no landing
        self.is_drone_ready: bool = False

        self.latest_target: tuple[float, float, float] | None = None
        self.latest_target_velocity: tuple[float, float] | None = None   # map frame, m/s


        self.current_mode: Mode = Mode.SEARCHING
        self.tracking_state_timer = self.create_timer(0.1, self.on_tracking_state_timer)
        

        self.is_locked: bool = False
        self.latest_lock_s: float | None = None #stamp of the latest lock message
        self.mission_locked: bool = False   # is_locked, but only while that image is fresh
        self.mission_lock_changed_at_s: float | None = None # mission clock, so it keeps counting without messages


        #subscriptions
        self.target_lock_subscriber = self.create_subscription(
            msg_type = TargetLock,
            topic = '/target_lock',
            callback = self.on_target_lock,
            qos_profile = 10,
        )


        self.target_esimate_subscriber = self.create_subscription(
                                                            msg_type = TargetEstimate,
                                                            topic = '/target_estimate',
                                                            callback = self.on_target_estimate,
                                                            qos_profile = 10,
                                                        )
        
        self.drone_state_subscriber = self.create_subscription(
                                                        msg_type = DroneState,
                                                        topic = '/drone_state',
                                                        callback = self.on_drone_state,
                                                        qos_profile = 10,        
                                                        )


        self.drone_readiness_subscriber = self.create_subscription(
            msg_type = DroneReadiness,
            topic = '/drone_readiness',
            callback = self.on_drone_readiness,
            qos_profile = 10,
        )

        #publishers

        self.tracking_state_publisher = self.create_publisher(
            msg_type = TrackingState,
            topic = '/tracking_state',
            qos_profile=10,
        )

        self.drone_command_publisher = self.create_publisher(
                                                            msg_type = DroneCommand,
                                                            topic = '/drone_command',
                                                            qos_profile = 10,
                                                        )


        # service clients
        self.land_client = self.create_client(
            srv_type = Trigger,
            srv_name = '/land',
        )

    def _validate_drone_state(self, target_timestamp: TimeMsg) -> bool:

        if (
            self.latest_drone_position is None
            or self.latest_drone_timestamp is None
        ):
            return False

        target_time_ns = Time.from_msg(target_timestamp).nanoseconds
        drone_time_ns = Time.from_msg(self.latest_drone_timestamp).nanoseconds

        timestamp_difference_ns = abs(target_time_ns - drone_time_ns)

        if timestamp_difference_ns > MAX_TIMESTAMP_DIFFERENCE_NS:
            # without this a clock mismatch (e.g. PX4 on wall time) silently stops all following
            self.get_logger().warning(
                f"dropping target estimate: {timestamp_difference_ns / 1e6:.0f} ms from drone state",
                throttle_duration_sec=2.0,
            )
            return False

        return True

    def on_target_lock(self, msg: TargetLock):
        """callback to propagate target state based on current msg target lock"""

        self.is_locked = msg.target_locked
        self.latest_lock_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9


    def on_tracking_state_timer(self):
        
        if self.latest_lock_s is None:
            return

        now_s = self.get_clock().now().nanoseconds * 1e-9


        self.mission_locked, self.mission_lock_changed_at_s = mission_lock(
            is_locked = self.is_locked,
            newest_image_s = self.latest_lock_s,
            now_s = now_s,
            stale_after_s = self.stale_after_s,
            was_locked = self.mission_locked,
            changed_at_s = self.mission_lock_changed_at_s,
        )
        lock_unchanged_for_s = now_s - self.mission_lock_changed_at_s

        if self.search_started_at_s is None:
            searching_for_s = 0.0
        else:
            searching_for_s = now_s - self.search_started_at_s


        if self.home_position is None or self.latest_drone_position is None:
            home_distance_m = math.inf
        else:
            home_distance_m = math.hypot(
                self.latest_drone_position.x - self.home_position[0],
                self.latest_drone_position.y - self.home_position[1],
            )

        mode = next_mode(
            mode = self.current_mode,
            is_locked = self.mission_locked,
            lock_unchanged_for_s = lock_unchanged_for_s,
            min_lock_s = self.min_lock_s,
            give_up_s = self.give_up_s,
            searching_for_s = searching_for_s,
            full_turn_s = self.full_turn_s,
            home_distance_m = home_distance_m,
            home_radius_m = self.home_radius_m,
            drone_speed_mps = self.latest_drone_speed_mps,
            land_max_speed_mps = self.land_max_speed_mps,
        )

        if mode != self.current_mode:
            self.get_logger().info(
                f"Tracking State changed: "
                f"{Mode(self.current_mode).name} -> {Mode(mode).name}"
            )
            
            self._on_mode_entered(mode)

        self.current_mode = mode

        tracking_state_msg = TrackingState()

        tracking_state_msg.header.stamp = self.get_clock().now().to_msg()
        tracking_state_msg.state = self.current_mode

        self.tracking_state_publisher.publish(tracking_state_msg)
        
        if not self.is_drone_ready:
            return
        
        if self.home_position is None and self.latest_drone_position is not None:
            self.home_position = (
                self.latest_drone_position.x,
                self.latest_drone_position.y,
                self.latest_drone_position.z,
                )

        
        if self.current_mode in (Mode.TRACKING, Mode.LOST):
            self.send_follow_command()

        elif self.current_mode == Mode.SEARCHING:
            self.send_search_command()

        elif self.current_mode == Mode.GOING_HOME:
            self.send_go_home_command()




    def on_drone_state(self, msg: DroneState):
        """callback method for topic drone_state, in frame_id MAP"""
        
        self.latest_drone_position = msg.pose.position
        self.latest_drone_timestamp = msg.header.stamp
        self.latest_drone_speed_mps = math.hypot(msg.velocity.x, msg.velocity.y)


    def on_drone_readiness(self, msg: DroneReadiness):
        """callback to assess drone readiness for control commands. bool which is True or False"""
        self.is_drone_ready = msg.ready_for_commands

    def request_land(self):
        """ask the adapter to land; the answer arrives in on_land_response"""
        if not self.land_client.service_is_ready():
            self.get_logger().error("/land service not available, cannot land")
            return
        
        future = self.land_client.call_async(Trigger.Request())
        future.add_done_callback(self.on_land_response)


    def on_land_response(self, future: Future):
        """log adapter's answer to a land request"""
        response = future.result()

        if response.success:
            self.get_logger().info(f"landing: {response.message}")
        else:
            self.get_logger().error(f"land refused: {response.message}")


    def on_target_estimate(self, msg: TargetEstimate):
        """callback method for target_estimate subcription"""


        timestamp = msg.header.stamp

        if not self._validate_drone_state(timestamp):
            return

        if not self.is_drone_ready:
            return




        # target estimate coordinates, frame_id MAP
        # we gather the target's ESTIMATED coordinates
        tx, ty, tz = (
                        msg.pose_estimate.pose.position.x,
                        msg.pose_estimate.pose.position.y,
                        msg.pose_estimate.pose.position.z,
                    )


        self.latest_target = (tx, ty, tz)
        self.latest_target_velocity = (
                        msg.twist_estimate.twist.linear.x,
                        msg.twist_estimate.twist.linear.y,
                    )




    def send_follow_command(self):
        """method for issuing drone commands"""
        
        if self.latest_drone_position is None:
            return

        if self.latest_target is None:
            return

        tx, ty, tz = self.latest_target

        dx, dy, dz = (
                        self.latest_drone_position.x,
                        self.latest_drone_position.y,
                        self.latest_drone_position.z,
                    )

        vx = tx - dx
        vy = ty - dy
        
        direction = get_unit_direction(vx, vy)

        if direction is None:
            self.get_logger().warning(f"direction is small (r_distance ~ 0, bailing on direction distace)")
            return

        standoff_x, standoff_y = get_standoff_point_xy(
                                            target_x = tx, 
                                            target_y = ty, 
                                            unit_direction = direction, 
                                            standoff_distance = self.standoff_m,
                                            )

        standoff_z = tz + self.follow_height_m   # tz is the ground under the person's feet

        yaw = get_yaw(vy, vx)


        standoff_x, standoff_y = limit_step((dx, dy), (standoff_x, standoff_y), self.max_step_m)

        drone_cmd = DroneCommand()
        
        # no lock: send no position so px4_adapter keeps the last one; recomputing it here would let the hold point
        # slide around the standoff circle as the drone moves
        drone_cmd.use_position = self.mission_locked
        drone_cmd.position_cmd.x = standoff_x
        drone_cmd.position_cmd.y = standoff_y
        drone_cmd.position_cmd.z = standoff_z

        drone_cmd.yaw_mode = drone_cmd.YAW_MODE_ANGLE
        drone_cmd.yaw_rad_enu = yaw

        # only while TRACKING: in LOST the last velocity is stale and would push the drone past the setpoint
        if self.velocity_feedforward and self.current_mode == Mode.TRACKING and self.latest_target_velocity is not None:
            drone_cmd.use_velocity = True
            drone_cmd.velocity_cmd.x, drone_cmd.velocity_cmd.y = self.latest_target_velocity
            drone_cmd.velocity_cmd.z = 0.0

        self._publish_command(drone_cmd)


    def send_go_home_command(self):
        """fly toward the home point, at most max_step_m per command, at home height; heading left as it is"""

        if self.latest_drone_position is None or self.home_position is None:
            return


        hx, hy, hz = self.home_position

        dx, dy = (
                        self.latest_drone_position.x,
                        self.latest_drone_position.y,
                    )


        step_x, step_y = limit_step((dx, dy), (hx, hy), self.max_step_m)

        drone_cmd = DroneCommand()
        
        drone_cmd.use_position = True
        drone_cmd.position_cmd.x = step_x
        drone_cmd.position_cmd.y = step_y
        drone_cmd.position_cmd.z = hz

        drone_cmd.yaw_mode = drone_cmd.YAW_MODE_IGNORE

        self._publish_command(drone_cmd)


    def send_search_command(self):
        """method for turning the drone on the spot at the search rate; position target is left unchanged"""

        if self.search_started_at_s is None:
            self.search_started_at_s = self.get_clock().now().nanoseconds * 1e-9

        drone_cmd = DroneCommand()

        drone_cmd.use_position = False
        drone_cmd.yaw_mode = drone_cmd.YAW_MODE_RATE
        drone_cmd.yaw_rate_radps_enu = self.search_rate_radps

        self._publish_command(drone_cmd)


    def _on_mode_entered(self, mode: Mode):
        """one-off jobs that run once, on the tick a new mode starts"""

        self.search_started_at_s = None # fresh search  clock when entering new mode

        if mode != Mode.TRACKING:
            self.latest_target_velocity = None # only TRACKING sends it; after a re-lock wait for a fresh estimate

        if mode == Mode.SEARCHING:
            self.latest_target = None # new search --> forget old target

        elif mode == Mode.LANDING:
            self.request_land()

    def _publish_command(self, drone_cmd: DroneCommand):
        """helper method for publishing a drone command"""

        drone_cmd.header.stamp = self.get_clock().now().to_msg()
        drone_cmd.header.frame_id = FRAME_ID_MAP
        self.drone_command_publisher.publish(drone_cmd)


def next_mode(*,
            mode: int, 
            is_locked: bool, 
            lock_unchanged_for_s: float,
            min_lock_s: float,
            give_up_s: float,
            searching_for_s: float,
            full_turn_s: float,
            home_distance_m: float,
            home_radius_m: float,
            drone_speed_mps: float,
            land_max_speed_mps: float,
            ) -> int:

            if mode == Mode.SEARCHING:
                if is_locked and (lock_unchanged_for_s >= min_lock_s):
                    return Mode.TRACKING

                if searching_for_s >= full_turn_s:
                    return Mode.GOING_HOME
            
            elif mode == Mode.GOING_HOME:
                # px4 lands a braking distance ahead if still moving, so wait until slow over home
                if home_distance_m <= home_radius_m and drone_speed_mps <= land_max_speed_mps:
                    return Mode.LANDING

            elif mode == Mode.TRACKING:
                if not is_locked:
                    return Mode.LOST

            elif mode == Mode.LOST:
                if is_locked and (lock_unchanged_for_s >= min_lock_s):
                    return Mode.TRACKING
                
                if not is_locked and (lock_unchanged_for_s > give_up_s):
                    return Mode.SEARCHING

            return mode


def mission_lock(*,
                is_locked: bool,
                newest_image_s: float,
                now_s: float,
                stale_after_s: float,
                was_locked: bool,
                changed_at_s: float | None,
                ) -> tuple[bool, float]:
    """the detector's lock, but only while its newest image is fresh on the mission's own clock.
    a stopped camera sends no more lock messages and a frozen one keeps the old stamp, so both go stale.
    returns (locked, when locked last changed); all times in sim seconds"""

    locked = is_locked and (now_s - newest_image_s) <= stale_after_s

    if changed_at_s is None or locked != was_locked:
        return locked, now_s

    return locked, changed_at_s







def main(args=None):

    rclpy.init(args=args)
    mission_controller = MissionController()
    try:
        rclpy.spin(mission_controller)

    finally:
        mission_controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()