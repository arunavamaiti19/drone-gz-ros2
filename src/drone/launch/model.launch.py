"""Start Gazebo, the topic bridge and one of the two controllers."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # Installed package folders
    pkg_drone = get_package_share_directory('drone')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Files used from this package
    world_file = os.path.join(pkg_drone, 'worlds', 'bebop1.sdf')
    bridge_config = os.path.join(pkg_drone, 'parameters', 'bridge_params.yaml')
    waypoints_file = os.path.join(pkg_drone, 'parameters', 'waypoints.yaml')

    # mode:=waypoint (default) or mode:=altitude. Only one controller may run,
    # because both send commands on /bebop1/cmd_vel.
    mode_argument = DeclareLaunchArgument(
        'mode',
        default_value='waypoint',
        choices=['waypoint', 'altitude'],
        description='waypoint: fly the waypoints; altitude: hold a height'
    )
    mode = LaunchConfiguration('mode')
    if_waypoint = IfCondition(EqualsSubstitution(mode, 'waypoint'))
    if_altitude = IfCondition(EqualsSubstitution(mode, 'altitude'))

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

    # Altitude mode: height controller (drone/controller_node.py)
    controller_node = Node(
        package='drone',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=if_altitude
    )

    # Waypoint mode: flies the points in parameters/waypoints.yaml
    waypoint_controller = Node(
        package='drone',
        executable='waypoint_controller',
        name='waypoint_controller',
        output='screen',
        parameters=[waypoints_file, {'use_sim_time': True}],
        condition=if_waypoint
    )

    # Waypoint mode: draws the graphs (drone/plotter.py)
    plotter = Node(
        package='drone',
        executable='plotter',
        name='plotter',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=if_waypoint
    )

    return LaunchDescription([
        mode_argument,
        set_gz_resource_path,
        gz_sim,
        ros_gz_bridge,
        controller_node,
        waypoint_controller,
        plotter,
    ])
