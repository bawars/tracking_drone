from launch import LaunchDescription
from launch_ros.actions import Node

gz_path_camera = '/world/tracking/model/x500_depth_0/link/camera_link/sensor/IMX214'
gz_path_image = gz_path_camera + '/image'
gz_path_camera_info = gz_path_camera + '/camera_info'

def generate_launch_description():

    launch_description = LaunchDescription()

    image_bridge_remap = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name = 'image_bridge',
        arguments=[gz_path_image +'@sensor_msgs/msg/Image@gz.msgs.Image'],
        remappings=[(gz_path_image, '/front_camera/image_raw')]
    )

    camera_info_bridge_remap = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name = 'camera_info_bridge',
        arguments=[gz_path_camera_info + '@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo'],
        remappings= [(gz_path_camera_info, '/front_camera/camera_info')]
    )


    gz_odometry_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name = 'odometry_bridge',
        arguments=['/model/target_person/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
        remappings=[('/model/target_person/odometry', '/eval/target_truth')]
    )


    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen',
    )


    launch_description.add_action(image_bridge_remap)
    launch_description.add_action(camera_info_bridge_remap)
    launch_description.add_action(clock_bridge)
    launch_description.add_action(gz_odometry_bridge)



    return launch_description