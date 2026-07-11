from launch import LaunchDescription
from launch_ros.actions import Node

gz_path_camera = '/world/tracking/model/x500_depth_0/link/camera_link/sensor/IMX214'
gz_path_image = gz_path_camera + '/image'
gz_path_camera_info = gz_path_camera + '/camera_info'

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[gz_path_image +'@sensor_msgs/msg/Image@gz.msgs.Image'],
            remappings=[(gz_path_image, '/front_camera/image_raw')]
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[gz_path_camera_info + '@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo'],
            remappings= [(gz_path_camera_info, '/front_camera/camera_info')]
        )
    ])