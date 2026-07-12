import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node



def generate_launch_description():

    launch_description = LaunchDescription()

    camera_bridge_launch = IncludeLaunchDescription(
        
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_adapter'),
                'launch/camera_bridge_launch.py'
            )
        )
    )

    target_detector_node = Node(
        package = 'perception',
        executable = 'target_detector',
    )


    launch_description.add_action(camera_bridge_launch)
    launch_description.add_action(target_detector_node)

    return launch_description


