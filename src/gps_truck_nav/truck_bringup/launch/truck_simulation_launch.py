"""Gazebo and robot state only; localization and Navigation2 are separate."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def robot_state_publisher(context):
    # Resolve the explicit prospective URDF at launch time, without shell/xacro
    # execution. The default retains the canonical historical description.
    path = Path(LaunchConfiguration('robot_description_file').perform(context))
    robot_description = path.read_text(encoding='utf-8')
    return [Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                     'robot_description': robot_description}])]


def gazebo_server(context):
    command = ['gzserver', '--verbose', LaunchConfiguration('world'), '-s', 'libgazebo_ros_init.so']
    rate = LaunchConfiguration('gazebo_clock_rate_hz').perform(context)
    if rate != 'default':
        source = LaunchConfiguration('gazebo_profile_source', default='').perform(context)
        routing = LaunchConfiguration('actuation_routing', default='legacy').perform(context)
        if (rate != '50.0' or routing != 'isolated'
                or source != '/opt/auto_tuning/config/plant_candidate/navigation/candidate20kmh.yaml'):
            raise ValueError('DDS-5F requires isolated candidate20kmh and 50.0 Hz')
        # Gazebo Classic owns -p (log playback). Scope the ROS override to /gazebo.
        command.extend(['--ros-args', '--param', f'gazebo:publish_rate:={rate}', '--'])
    return [ExecuteProcess(cmd=command, output='screen')]


def generate_launch_description():
    bringup_dir = get_package_share_directory('truck_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(bringup_dir, 'worlds', 'empty_ground.world')),
        DeclareLaunchArgument('robot_description_file', default_value=os.path.join(bringup_dir, 'urdf', 'arocs_truck.urdf')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_gzclient', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('gazebo_clock_rate_hz', default_value='default', choices=['default', '50.0']),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', [
            os.path.join(bringup_dir, 'models'), os.pathsep,
            '/usr/share/gazebo-11/models', os.pathsep,
            EnvironmentVariable('GAZEBO_MODEL_PATH', default_value='')]),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', [
            os.path.join(bringup_dir, 'worlds'), os.pathsep,
            '/usr/share/gazebo-11', os.pathsep,
            EnvironmentVariable('GAZEBO_RESOURCE_PATH', default_value='')]),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        OpaqueFunction(function=gazebo_server),
        ExecuteProcess(
            cmd=['gzclient', '--verbose'], output='screen',
            condition=IfCondition(LaunchConfiguration('use_gzclient'))),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(bringup_dir, 'rviz', 'truck.rviz')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('use_rviz'))),
        OpaqueFunction(function=robot_state_publisher),
    ])
