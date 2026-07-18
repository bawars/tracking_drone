
from px4_adapter.drone_state_publisher import _convert_ned_to_enu_vector3, _convert_attitude_frd_ned_to_flu_enu, _convert_timestamp_us_to_ros_time
from scipy.spatial.transform import Rotation
from numpy.testing import assert_allclose
import numpy as np

from drone_interfaces.msg import DroneState
from px4_msgs.msg import VehicleLocalPosition

def test_ned_to_enu_converter():

       x_ned = 1
       y_ned = 2
       z_ned = -3

       enu_output = _convert_ned_to_enu_vector3(x_ned, y_ned, z_ned)

       assert enu_output == (2,1,3)


def test_convert_attitude_frd_ned_to_flu_enu():
    px4_quaternion_wxyz = (1.0, 0.0, 0.0, 0.0)
    forward_flu = (1.0, 0.0, 0.0)
    expected_enu = (0.0, 1.0, 0.0)

    quaternion_xyzw = _convert_attitude_frd_ned_to_flu_enu(px4_quaternion_wxyz)

    rotation = Rotation.from_quat(quaternion_xyzw)
    actual_enu = rotation.apply(forward_flu)

    assert_allclose(actual_enu, expected_enu, atol=1e-7)


def test_convert_90deg_yaw_frd_ned_to_flu_enu():
    px4_quaternion_wxyz = (
        np.cos(np.pi / 4),
        0.0,
        0.0,
        np.sin(np.pi / 4),
    )
    forward_flu = (1.0, 0.0, 0.0)
    expected_enu = (1.0, 0.0, 0.0)

    quaternion_xyzw = _convert_attitude_frd_ned_to_flu_enu(
        px4_quaternion_wxyz
    )

    rotation = Rotation.from_quat(quaternion_xyzw)
    actual_enu = rotation.apply(forward_flu)

    assert_allclose(actual_enu, expected_enu, atol=1e-7)


def test_timestamp_us_to_ros_conversion():

    timestamp_sample = 65_912_000

    ros_timestamp = _convert_timestamp_us_to_ros_time(timestamp_sample)
    
    assert ros_timestamp.sec == 65
    assert ros_timestamp.nanosec == 912_000_000