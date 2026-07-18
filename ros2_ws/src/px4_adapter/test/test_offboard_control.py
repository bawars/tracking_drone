import rclpy
from rclpy.duration import Duration

from px4_msgs.msg import VehicleStatus

from px4_adapter.offboard_control import OffboardControl
from px4_adapter.px4_constants import YAW_RATE_TIMEOUT_SEC
from px4_adapter.flight_sequence import FlightState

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
    msg = VehicleStatus()
    try:
        of.yaw_rate_radps_ned = 1.5
        # of.has_received_vehicle_status = True
        msg.pre_flight_checks_pass = True

        of.on_vehicle_status(msg)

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
    msg = VehicleStatus()

    try:
        offboard_control.yaw_rate_radps_ned = 2.0
        msg.pre_flight_checks_pass = True
        offboard_control.on_vehicle_status(msg)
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



def test_timer_waits_until_preflight_checks_pass():
    rclpy.init()
    offboard_control = OffboardControl()

    try:
        status_msg = VehicleStatus()
        status_msg.pre_flight_checks_pass = False

        offboard_control.on_vehicle_status(status_msg)

        offboard_control.publish_offboard_heartbeat = Mock()
        offboard_control.publish_trajectory_setpoint = Mock()

        offboard_control.send_position_cmd()

        assert offboard_control.has_received_vehicle_status is True 
        assert offboard_control.flight_sequence.offboarding_elapsed == 0.0
        offboard_control.publish_offboard_heartbeat.assert_not_called()
        offboard_control.publish_trajectory_setpoint.assert_not_called()


    finally:
        offboard_control.destroy_node()
        rclpy.shutdown()



def test_failed_preflight_flag_does_not_stop_active_offboard_stream():

    rclpy.init()
    of = OffboardControl()
    msg = VehicleStatus()
    
    try:
        of.flight_sequence.current_state = FlightState.OFFBOARD_ACTIVE
        msg.pre_flight_checks_pass = False

        of.on_vehicle_status(msg)

        of.publish_offboard_heartbeat = Mock()
        of.publish_trajectory_setpoint = Mock()

        of.send_position_cmd()

        of.publish_offboard_heartbeat.assert_called_once()
        of.publish_trajectory_setpoint.assert_called_once()

    finally:
        of.destroy_node()
        rclpy.shutdown()

