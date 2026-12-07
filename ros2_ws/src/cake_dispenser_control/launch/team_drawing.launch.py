"""Run the team's drawing program against an already-running combined simulator."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('design', default_value='circle',
                              choices=['circle', 'star', 'smiley']),
        DeclareLaunchArgument('source', default_value='configured',
                              choices=['configured', 'cv']),
        Node(package='cake_moveit', executable='draw_design', output='screen',
             arguments=[LaunchConfiguration('design'), '--source', LaunchConfiguration('source')],
             parameters=[PathJoinSubstitution([
                 FindPackageShare('cake_dispenser_control'), 'config', 'team_drawing.yaml'])]),
    ])
