from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Installed package folders
    pkg_drone = get_package_share_directory('drone')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Files used from this package
    world_file = os.path.join(pkg_drone, 'worlds', 'bebop1.sdf')
    bridge_config = os.path.join(pkg_drone, 'parameters', 'bridge_params.yaml')

    # Tell Gazebo where to find model://parrot_bebop_2
    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_drone, 'models')
    )

    # Gazebo with our world (-r: start running, -v 4: detailed log)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r -v 4 {world_file}'
        }.items()
    )

    # ROS <-> Gazebo bridge (topics listed in bridge_params.yaml)
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=[
            '--ros-args',
            '--param', f'config_file:={bridge_config}'
        ],
        parameters=[{'use_sim_time': True}]
    )

    # Height controller (drone/controller_node.py)
    controller_node = Node(
        package='drone',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        ros_gz_bridge,
        controller_node,
    ])
