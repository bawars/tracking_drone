# PX4 protocol facts: command IDs, addressing, QoS and topic names

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleCommand

#VEHICLE_CMD_DO_SET_MODE (176), # OFFBOARDING; PX4 <-> MAVLINK
CMD_SET_MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
PX4_BASE_MODE_CUSTOM = 1.0   # param1 for "VEHICLE_CMD_DO_SET_MODE (176)"; tells MAVLINK (MAV_CMD_DO_SET_MODE (176) -> MAV_MODE_FLAG) that we are enabling CUSTOM mode.
PX4_MAIN_MODE_OFFBOARD = 6.0 # param2 for "VEHICLE_CMD_DO_SET_MODE (176)"; tells PX4 that our main mode will be to OFFBOARD the vehicle, 


# ARM/DISARM; VEHICLE_CMD_COMPONENT_ARM_DISARM = 400, --- param1
CMD_ARM_DISARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
ARM = 1.0

# LAND; VEHICLE_CMD_NAV_LAND = 21, no params needed
CMD_LAND = VehicleCommand.VEHICLE_CMD_NAV_LAND


# MAVLINK adressing; VEHICLE_COMMAND args/params
TARGET_SYSTEM_ID = 1    # system targeted (e.g. drone)
SOURCE_SYSTEM_ID = 1    # source of command (e.g. if a companion computer commands the target)
MAV_COMP_ID_AUTOPILOT = 1   # target_component; we are adressing the flight controller
SOURCE_COMPONENT_ID = 1     # source_component: this offboard sender

#####################################################################################################



PX4_SUB_QOS = QoSProfile(
    reliability = ReliabilityPolicy.BEST_EFFORT,
    durability = DurabilityPolicy.TRANSIENT_LOCAL,
    history = HistoryPolicy.KEEP_LAST,
    depth = 10

)


##########################################################################################





# PX4 topics (uXRCE-DDS bridge).
TOPIC_OFFBOARD_CONTROL_MODE = "/fmu/in/offboard_control_mode"
TOPIC_TRAJECTORY_SETPOINT = "/fmu/in/trajectory_setpoint"
TOPIC_VEHICLE_COMMAND = "/fmu/in/vehicle_command"
TOPIC_VEHICLE_COMMAND_ACK = "/fmu/out/vehicle_command_ack"
TOPIC_VEHICLE_STATUS = "/fmu/out/vehicle_status_v1"
TOPIC_VEHICLE_LOCAL_POSITION = "/fmu/out/vehicle_local_position_v1"
TOPIC_VEHICLE_ATTITUDE = "/fmu/out/vehicle_attitude"
