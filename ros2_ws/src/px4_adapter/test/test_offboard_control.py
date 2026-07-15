import rclpy
from rclpy.duration import Duration

from px4_adapter.offboard_control import OffboardControl
from px4_adapter.px4_constants import YAW_RATE_TIMEOUT_SEC

from unittest.mock import Mock


def test_timer_waits_for_first_vehicle_status():
    rclpy.init()
    of = OffboardControl()

    try:
        of.publish_offboard_heartbeat = Mock()
        of.publish_trajectory_setpoint = Mock()

        of.send_position_cmd()

        assert of.flight_sequence.offboarding_elapsed == 0.0
        of.publish_offboard_heartbeat.assert_not_called()
        of.publish_trajectory_setpoint.assert_not_called()

    finally:
        of.destroy_node()
        rclpy.shutdown()


def test_fresh_yaw_rate_is_retained():
    rclpy.init()
    of = OffboardControl()

    try:
        of.yaw_rate_radps_ned = 1.5
        of.has_received_vehicle_status = True
        fresh_age = Duration(
            seconds=YAW_RATE_TIMEOUT_SEC / 2
        )
        arrival_time = of.get_clock().now() - fresh_age
        of.yaw_rate_arrival_time = arrival_time

        of.send_position_cmd()

        assert of.yaw_rate_radps_ned == 1.5
        assert of.yaw_rate_arrival_time == arrival_time

    finally:
        of.destroy_node()
        rclpy.shutdown()

def test_expired_cached_yaw_rate():

    rclpy.init()
    offboard_control = OffboardControl()

    try:
        offboard_control.yaw_rate_radps_ned = 2.0
        offboard_control.has_received_vehicle_status = True

        expired_age = Duration(
            seconds = YAW_RATE_TIMEOUT_SEC + 0.1
        )

        offboard_control.yaw_rate_arrival_time = (
            offboard_control.get_clock().now() - expired_age
        )

        offboard_control.send_position_cmd()

        assert offboard_control.yaw_rate_radps_ned is None
        assert offboard_control.yaw_rate_arrival_time is None


    finally:
        offboard_control.destroy_node()
        rclpy.shutdown()