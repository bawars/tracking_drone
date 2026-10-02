"""File for holding all coordinate conversions;

ROS uses ENU:   x = east,
                y = North,
                z = Up

PX4 uses NED:   x = North,
                y = East,
                z = Down,


Plain numbers in and out; no ROS dependencies """

from scipy.spatial.transform import Rotation
import math


FRAME_ID_MAP = 'map'    # ENU world frame (our frame, not PX4 which is NED)
FRAME_ID_BASE_LINK = "base_link"  # the drone's body
FRAME_ID_GROUND = "ground"        # ground level under the map origin

FLU_TO_FRD = Rotation.from_euler("x", 180, degrees=True)
NED_TO_ENU = Rotation.from_matrix([
    [0, 1, 0],
    [1, 0, 0],
    [0, 0, -1],
])

def _swap_xy_flip_z(v: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z = v
    return (y, x, -z)


def enu_to_ned(
    position_enu: tuple[float, float, float]) -> tuple[float, float, float]:
    # ENU: [east, north, up]
    # NED: [north, east, down]
    
    return _swap_xy_flip_z(position_enu)



def ned_to_enu(
    position_ned: tuple[float, float, float]) -> tuple[float, float, float]:

    return (
        _swap_xy_flip_z(position_ned)
    )

def wrap_pi(angle: float) -> float:
    """wraps any angle into the range [-pi, pi)"""
    return (angle + math.pi)%(2*math.pi) - math.pi


def yaw_enu_to_ned(yaw: float) -> float:
    """ENU measures angles CCW from x-axis,
    NED measures CW from the north; wrap to (-pi, pi) 
    yaw_ned = wrap(pi/2 - yaw_enu) """
    return wrap_pi((math.pi / 2) - yaw)



def yaw_rate_enu_to_ned(yaw_rate: float) -> float:
    return -yaw_rate

def attitude_frd_ned_to_flu_enu(q_xyzw: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """Drone orientation from PX4's convention to ROS's convention.

    input:  (x, y, z, w) quaternion, rotating the FRD body frame into NED
    output: (x, y, z, w) quaternion, rotating the FLU body frame into ENU
    """
    frd_to_ned = Rotation.from_quat(q_xyzw)
    flu_to_enu = NED_TO_ENU * frd_to_ned * FLU_TO_FRD
    x, y, z, w = flu_to_enu.as_quat()
    return (float(x), float(y), float(z), float(w))