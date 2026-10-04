std_msgs/Header header # NB: We want world frame in ENU convention, consistent with DroneState package

geometry_msgs/PoseWithCovariance pose_estimate # SI units
geometry_msgs/TwistWithCovariance twist_estimate # SI units # covariance: only the x/y block is filled; 1e6 on the diagonal = not estimated. and TWIST in ROS is in the moving object's world frame, not world frame per se.

