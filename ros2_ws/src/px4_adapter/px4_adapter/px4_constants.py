# File for constants used to communicate with px4 firmware

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleCommand

#VEHICLE_CMD_DO_SET_MODE (176), # OFFBOARDING; PX4 <-> MAVLINK
CMD_SET_MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
PX4_BASE_MODE_CUSTOM = 1.0   # param1 for "VEHICLE_CMD_DO_SET_MODE (176)"; tells MAVLINK (MAV_CMD_DO_SET_MODE (176) -> MAV_MODE_FLAG) that we are enabling CUSTOM mode.
PX4_MAIN_MODE_OFFBOARD = 6.0 # param2 for "VEHICLE_CMD_DO_SET_MODE (176)"; tells PX4 that our main mode will be to OFFBOARD the vehicle, 


# ARM/DISARM; VEHICLE_CMD_COMPONENT_ARM_DISARM = 400, --- param1
CMD_ARM_DISARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
ARM = 1.0
DISARM = 0.0


# MAVLINK adressing; VEHICLE_COMMAND args/params
TARGET_SYSTEM_ID = 1    # system targeted (e.g. drone)
SOURCE_SYSTEM_ID = 1    # source of command (e.g. if a companion computer commands the target)
MAV_COMP_ID_AUTOPILOT = 1   # target_component; we are adressing the flight controller
SOURCE_COMPONENT_ID = 1     # source_component: this offboard sender

#####################################################################################################

# CMD_ACK RESULTS (there are many more..) at px4_msgs/msg/VehicleCommandAck.msg:
CMD_ACCEPTED = 0
CMD_DENIED = 2

PX4_SUB_QOS = QoSProfile(
    reliability = ReliabilityPolicy.BEST_EFFORT,
    durability = DurabilityPolicy.TRANSIENT_LOCAL,
    history = HistoryPolicy.KEEP_LAST,
    depth = 10

)


##########################################################################################
# DRONECOMMAND RELATED CONSTANTS
YAW_RATE_TIMEOUT_SEC = 0.3


########################################################################################
#### DRONE_STATE_PUBLISHER_CONSTANTS

MAX_SAMPLE_DIFF_US = 50_000 # 50 thousand microseconds --> 50 millisecs
FRAME_ID_MAP = "map"
FRAME_ID_BASE_LINK = "base_link"
FRAME_ID_GROUND = "ground"


POSITION_TOLERANCE = 0.15 #m
SPEED_TOLERANCE = 0.1   # m/s