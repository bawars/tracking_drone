import rclpy
from rclpy.node import Node
from rclpy.time import Time

from drone_interfaces.msg import TargetLock, TrackingState
from enum import IntEnum

class Mode(IntEnum):
    SEARCHING = TrackingState.SEARCHING
    TRACKING = TrackingState.TRACKING
    LOST = TrackingState.LOST


class MissionController(Node):

    def __init__(self):

        super().__init__('mission_controller')



        self.declare_parameter('min_lock_s', 0.8)
        self.declare_parameter('give_up_s', 3.0)
        #retrieve param vars
        self.min_lock_s = self.get_parameter('min_lock_s').value
        self.give_up_s = self.get_parameter('give_up_s').value


        self.current_mode: int = TrackingState.SEARCHING
        self.tracking_state_timer = self.create_timer(0.1, self.on_tracking_state_timer)
        

        self.is_locked: bool = False  

        self.lock_changed_at_s: float | None = None # stamp when target_lock last flipped
        self.latest_lock_s: float | None = None #stamp of the latest lock message


        #subscriptions
        self.target_lock_subscriber = self.create_subscription(
            msg_type = TargetLock,
            topic = '/target_lock',
            callback = self.on_target_lock,
            qos_profile = 10,
        )


        #publishers

        self.tracking_state_publisher = self.create_publisher(
            msg_type = TrackingState,
            topic = '/tracking_state',
            qos_profile=10,
        )



    def on_target_lock(self, msg: TargetLock):
        """callback to propagate target state based on current msg target lock"""

        time_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9

        if self.latest_lock_s is None:
            self.lock_changed_at_s = time_s

        elif msg.target_locked != self.is_locked:
            self.lock_changed_at_s = time_s

        self.is_locked = msg.target_locked
        self.latest_lock_s = time_s


    def on_tracking_state_timer(self):
        
        if self.latest_lock_s is None:
            return

        lock_unchanged_for_s = self.latest_lock_s - self.lock_changed_at_s

        mode = next_mode(
            mode = self.current_mode,
            is_locked = self.is_locked,
            lock_unchanged_for_s = lock_unchanged_for_s,
            min_lock_s = self.min_lock_s,
            give_up_s = self.give_up_s,
        )

        if mode != self.current_mode:
            self.get_logger().info(
                f"Tracking State changed: "
                f"{Mode(self.current_mode).name} -> {Mode(mode).name}"
            )

        self.current_mode = mode

        tracking_state_msg = TrackingState()

        tracking_state_msg.header.stamp = self.get_clock().now().to_msg()
        tracking_state_msg.state = self.current_mode

        self.tracking_state_publisher.publish(tracking_state_msg)


        

def next_mode(*,
            mode: int, 
            is_locked: bool, 
            lock_unchanged_for_s: float,
            min_lock_s: float,
            give_up_s: float,
            ) -> int:

            if mode == TrackingState.SEARCHING:
                if is_locked and (lock_unchanged_for_s >= min_lock_s):
                    return TrackingState.TRACKING

            elif mode == TrackingState.TRACKING:
                if not is_locked:
                    return TrackingState.LOST

            elif mode == TrackingState.LOST:
                if is_locked and (lock_unchanged_for_s >= min_lock_s):
                    return TrackingState.TRACKING
                
                if not is_locked and (lock_unchanged_for_s > give_up_s):
                    return TrackingState.SEARCHING

            return mode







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