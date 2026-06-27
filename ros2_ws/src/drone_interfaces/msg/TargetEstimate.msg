std_msgs/Header header # NB: We want world frame in ENU convention, consistent with DroneState package

geometry_msgs/PoseWithCovariance estimated_pose # SI units
geometry_msgs/TwistWithCovariance estimated_twist # SI units
