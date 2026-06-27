std_msgs/Header header  # use frame_id to match ENU convention


bool use_position
geometry_msgs/Vector3 position_cmd # SI: m



bool use_velocity
geometry_msgs/Vector3 velocity_cmd  # SI: m/s


bool use_acceleration
geometry_msgs/Vector3 accel_cmd # SI: m/s²

bool use_yaw    # yaw of interest when/if we need to know what direction the nose points
float64 yaw # rad [-pi, +pi], measured from x-axis, ccw. ENU, x-axis = 0 rad.


