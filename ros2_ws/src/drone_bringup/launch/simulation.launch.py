import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node



def generate_launch_description():

    launch_description = LaunchDescription()

    ################################################
    #### PATHS

    gz_adapter_path = get_package_share_directory('gz_adapter')


    px4_path = '/home/bawars/PX4-Autopilot'


    px4_models_path = os.path.join(
    px4_path, 'Tools', 'simulation', 'gz', 'models'
    )
    
    px4_worlds_path = os.path.join(
        px4_path, 'Tools', 'simulation', 'gz', 'worlds'
    )
    
    px4_plugins_path = os.path.join(
        px4_path, 'build', 'px4_sitl_default',
        'src', 'modules', 'simulation', 'gz_plugins'
    )
    
    px4_server_config_path = os.path.join(
        px4_path, 'src', 'modules', 'simulation',
        'gz_bridge', 'server.config'
    )

    installed_worlds_path = os.path.join(gz_adapter_path, 'worlds')
    tracking_world_path = os.path.join(
        installed_worlds_path, 'tracking.sdf'
    )

    ################################################

    
    
    gz_server_process = ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', tracking_world_path],
            additional_env={
                'GZ_SIM_RESOURCE_PATH': os.pathsep.join([
                    px4_models_path,
                    px4_worlds_path,
                    installed_worlds_path,
                ]),
                'GZ_SIM_SYSTEM_PLUGIN_PATH': px4_plugins_path,
                'GZ_SIM_SERVER_CONFIG_PATH': px4_server_config_path,
            },
            output='screen',
            )



    # px4_process = ExecuteProcess(
    #     cmd = ['make', 'px4_sitl', 'gz_x500_depth'],
    #     cwd = px4_path,
    #     additional_env = {
    #         'PX4_GZ_STANDALONE': '1',
    #         'PX4_GZ_WORLD': 'tracking',
    #         'PX4_GZ_MODELS': px4_models_path,
    #     },
    #     output = 'screen'

    # )

    camera_bridge_launch = IncludeLaunchDescription(
        
        PythonLaunchDescriptionSource(
            os.path.join(
                gz_adapter_path,
                'launch/camera_bridge_launch.py'
            )
        )
    )


    micro_xrce_launch = ExecuteProcess(
        cmd = ['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output = 'screen'
    )


    ##################################################
    offboard_control_node = Node(
        package = 'px4_adapter',
        executable = 'offboard_control',
        parameters = [{'use_sim_time': True}],
    )

    target_detector_node = Node(
        package = 'perception',
        executable = 'target_detector',
        parameters = [{'use_sim_time': True}],
    )



    tracking_controller_node = Node(
        package = 'control',
        executable = 'tracking_controller',
        parameters = [{'use_sim_time': True}],
    )

    drone_state_node = Node(
        package = 'px4_adapter',
        executable = 'drone_state',
        parameters = [{'use_sim_time': True}],
    )

    launch_description.add_action(gz_server_process)
    # launch_description.add_action(px4_process)
    launch_description.add_action(camera_bridge_launch)
    launch_description.add_action(micro_xrce_launch)
    launch_description.add_action(offboard_control_node)
    launch_description.add_action(target_detector_node)
    launch_description.add_action(tracking_controller_node)


    return launch_description


