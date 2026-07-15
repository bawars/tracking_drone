std_msgs/Header header  # use frame_id to match ENU convention


bool use_position
geometry_msgs/Vector3 position_cmd # SI: m



bool use_velocity
geometry_msgs/Vector3 velocity_cmd  # SI: m/s


bool use_acceleration
geometry_msgs/Vector3 accel_cmd # SI: m/s²



uint8 YAW_MODE_IGNORE=0  # do not care about specifying yaw command of any kind (defaults to 0)
uint8 YAW_MODE_ANGLE=1	# absolute yaw command ([-pi, +pi] rad)
uint8 YAW_MODE_RATE=2	# use yaw rate (rad/s)

uint8 yaw_mode

float64 yaw_rad_enu # rad [-pi, +pi], measured from x-axis, ccw. ENU, x-axis = 0 rad.
float64 yaw_rate_radps_enu # rad/s , ENU, CCW-positive.