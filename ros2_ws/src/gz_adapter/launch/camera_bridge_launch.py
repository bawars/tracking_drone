from launch import LaunchDescription
from launch_ros.actions import Node

gz_path = '/world/tracking/model/x500_depth_0/link/camera_link/sensor/IMX214/image'

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[gz_path+'@sensor_msgs/msg/Image@gz.msgs.Image'],
            remappings=[(gz_path, '/front_camera/image_raw')]
        )
    ])