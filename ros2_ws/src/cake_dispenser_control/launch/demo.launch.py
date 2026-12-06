"""Optional team-design demonstration; defaults to planning only."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('cake_dispenser_control'), 'config', 'demo.yaml'])
    execute = ParameterValue(LaunchConfiguration('execute'), value_type=bool)
    dispense = ParameterValue(LaunchConfiguration('dispense'), value_type=bool)
    interactive = ParameterValue(LaunchConfiguration('interactive'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('action', default_value='draw', choices=['prepare', 'draw']),
        DeclareLaunchArgument('design', default_value='circle',
                              choices=['circle', 'star', 'smiley']),
        DeclareLaunchArgument('execute', default_value='false'),
        DeclareLaunchArgument('dispense', default_value='false'),
        DeclareLaunchArgument('interactive', default_value='false'),
        DeclareLaunchArgument('geometry_source', default_value='configured',
                              choices=['configured', 'cv']),
        Node(package='cake_dispenser_control', executable='prepare_demo',
             parameters=[config, {'execute': execute}], output='screen',
             condition=LaunchConfigurationEquals('action', 'prepare')),
        Node(package='cake_dispenser_control', executable='draw_demo',
             parameters=[config, {'execute': execute, 'dispense': dispense,
                                  'interactive': interactive,
                                  'geometry_source': LaunchConfiguration('geometry_source'),
                                  'design': LaunchConfiguration('design')}],
             output='screen', condition=LaunchConfigurationEquals('action', 'draw')),
    ])
