import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory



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

    launch_description.add_action(camera_bridge_launch)

    return launch_description


