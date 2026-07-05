# File for constants used to communicate with px4 firmware

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# OFFBOARDING; PX4 <-> MAVLINK
PX4_BASE_MODE_CUSTOM = 1.0   # param1 for "VEHICLE_CMD_DO_SET_MODE (176)"; tells MAVLINK (MAV_CMD_DO_SET_MODE (176) -> MAV_MODE_FLAG) that we are enabling CUSTOM mode.
PX4_MAIN_MODE_OFFBOARD = 6.0 # param2 for "VEHICLE_CMD_DO_SET_MODE (176)"; tells PX4 that our main mode will be to OFFBOARD the vehicle, 

# ARM/DISARM; VEHICLE_CMD_COMPONENT_ARM_DISARM = 400, --- param1
ARM = 1.0
DISARM = 0.0


# MAVLINK adressing; VEHICLE_COMMAND args/params
TARGET_SYSTEM_ID = 1    # system targeted (e.g. drone)
SOURCE_SYSTEM_ID = 1    # source of command (e.g. if a companion computer commands the target)
MAV_COMP_ID_AUTOPILOT = 1   # target_component; we are adressing the flight controller
SOURCE_COMPONENT_ID = 1     # source_component: this offboard sender



PX4_SUB_QOS = QoSProfile(
    reliability = ReliabilityPolicy.BEST_EFFORT,
    durability = DurabilityPolicy.TRANSIENT_LOCAL,
    history = HistoryPolicy.KEEP_LAST,
    depth = 10

)