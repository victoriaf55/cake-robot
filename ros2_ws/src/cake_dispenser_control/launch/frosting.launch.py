"""Motor, flow and frosting; preview optional, synthetic demo explicitly opt-in."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    settings = LaunchConfiguration('params_file')
    preview = PathJoinSubstitution([
        FindPackageShare('cake_dispenser_description'), 'launch', 'display.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('cake_dispenser_control'), 'config', 'dispenser.yaml'])),
        DeclareLaunchArgument('preview', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('demo', default_value='false'),
        DeclareLaunchArgument('nozzle_frame', default_value='dispenser_nozzle_tip'),
        DeclareLaunchArgument('profile', default_value='round'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(preview),
                                 launch_arguments={'use_sim_time': LaunchConfiguration(
                                     'use_sim_time')}.items(),
                                 condition=IfCondition(LaunchConfiguration('preview'))),
        Node(package='cake_dispenser_control', executable='motor',
             parameters=[settings, {'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}], output='screen'),
        Node(package='cake_dispenser_control', executable='flow',
             parameters=[settings, {'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}], output='screen'),
        Node(package='cake_dispenser_control', executable='frosting',
             parameters=[settings, {
                 'nozzle_frame': LaunchConfiguration('nozzle_frame'),
                 'profile': LaunchConfiguration('profile'),
                 'use_sim_time': ParameterValue(
                     LaunchConfiguration('use_sim_time'), value_type=bool)}], output='screen'),
        Node(package='cake_dispenser_control', executable='demo_nozzle',
             parameters=[{'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('demo')), output='screen'),
    ])
