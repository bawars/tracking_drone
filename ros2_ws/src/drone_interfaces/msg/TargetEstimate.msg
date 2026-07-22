std_msgs/Header header # NB: We want world frame in ENU convention, consistent with DroneState package

geometry_msgs/PoseWithCovariance pose_estimate # SI units
geometry_msgs/TwistWithCovariance twist_estimate # SI units
