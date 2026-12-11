import os
import math

from launch import LaunchDescription

from launch.actions import IncludeLaunchDescription, ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node

neg_pi_div_two = - (math.pi/2)




def generate_launch_description():

    launch_description = LaunchDescription()


    launch_description.add_action(DeclareLaunchArgument(
        'follow_height_m',
        default_value='3.0',
        description='height above the person to follow at, in metre (with a decimal point)',
    ))

    # take off straight to the follow height so the tilted camera sees the whole person before the first lock
    launch_description.add_action(DeclareLaunchArgument(
        'takeoff_height_m',
        default_value=LaunchConfiguration('follow_height_m'),
        description='hover height after takeoff, in metre (with a decimal point); defaults to follow_height_m',
    ))

    # off by default; 2e compares the same walk with it off and on
    launch_description.add_action(DeclareLaunchArgument(
        'velocity_feedforward',
        default_value='false',
        description='true sends the person\'s estimated velocity to PX4 along with the follow position',
    ))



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
        parameters = [{
            'use_sim_time': True,
            'setpoint.takeoff_height_m': LaunchConfiguration('takeoff_height_m'),
        }],
    )


    target_detector_node = Node(
        package = 'perception',
        executable = 'target_detector',
        parameters = [{'use_sim_time': True}],
    )

    target_estimator_node = Node(
        package = 'perception',
        executable = 'target_estimator',
        parameters = [{'use_sim_time': True}],
    )

    drone_state_node = Node(
        package = 'px4_adapter',
        executable = 'drone_state',
        parameters = [{'use_sim_time': True}],
    )




    mission_controller_node = Node(
        package = 'control',
        executable = 'mission_controller',
        parameters = [{
            'use_sim_time': True,
            'follow_height_m': LaunchConfiguration('follow_height_m'),
            'velocity_feedforward': LaunchConfiguration('velocity_feedforward'),
        }],
    )
    ##################################################
    ### TRANSFORM(s)

    base_link_to_camera_link_tf_node= Node(
        package = 'tf2_ros',
        name = 'base_link_to_camera_link_static_tf',
        executable = 'static_transform_publisher',
        arguments = [
            '--x', '0.120', '--y', '0.030', '--z', '0.002',
            '--yaw', '0', '--pitch', '0.5236', '--roll', '0',
            '--frame-id', 'base_link', '--child-frame-id', 'camera_link'
        ]
    )

    camera_link_to_camera_optical_frame_tf_node = Node(
        package = 'tf2_ros',
        name = 'camera_link_to_camera_optical_frame_static_tf',
        executable = 'static_transform_publisher',
        arguments = [
            '--x', '0.01233', '--y', '-0.03000', '--z', '0.01878',
            '--yaw', str(neg_pi_div_two), '--pitch', '0', '--roll', str(neg_pi_div_two),
            '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'
        ]
    )
    



    ##################################################

    launch_description.add_action(gz_server_process)
    # launch_description.add_action(px4_process)
    launch_description.add_action(camera_bridge_launch)
    launch_description.add_action(micro_xrce_launch)
    launch_description.add_action(offboard_control_node)
    launch_description.add_action(target_detector_node)
    launch_description.add_action(target_estimator_node)
    launch_description.add_action(drone_state_node)
    launch_description.add_action(mission_controller_node)
    launch_description.add_action(base_link_to_camera_link_tf_node)
    launch_description.add_action(camera_link_to_camera_optical_frame_tf_node)



    return launch_description


