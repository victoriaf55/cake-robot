"""Combined Gazebo, MoveIt, motor, flow and frosting simulation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# Compose the complete Gazebo, MoveIt, CV, motor, flow, and frosting simulation.
def generate_launch_description():
    share = FindPackageShare("cake_dispenser_control")
    settings = PathJoinSubstitution([share, "config", "dispenser.yaml"])

    # Resolve one package-local launch file into an include action.
    def include(filename):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, "launch", filename])
            )
        )

    return LaunchDescription([
        DeclareLaunchArgument(
            "cv", default_value="false",
            description="Run synthetic RGB-D camera and cake detector"),
        DeclareLaunchArgument(
            "gazebo_scene", default_value="true",
            description="Spawn the visual cake/table mirror in Gazebo"),
        include("gazebo.launch.py"),
        include("moveit.launch.py"),
        Node(
            package="cake_dispenser_control",
            executable="gazebo_scene",
            parameters=[PathJoinSubstitution([share, "config", "scene.yaml"]),
                        {"show_camera": ParameterValue(
                            LaunchConfiguration("cv"), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration("gazebo_scene")),
            output="screen",
        ),

        Node(
            package="cake_dispenser_control",
            executable="motor",
            parameters=[
                settings,
                {
                    "use_sim_time": True,
                    "initial_position_m": 0.0,
                    "publish_controller_commands": True,
                },
            ],
            output="screen",
        ),

        Node(
            package="cake_dispenser_control",
            executable="flow",
            parameters=[settings, {"use_sim_time": True}],
            remappings=[
                ("/dispenser/joint_states", "/joint_states"),
            ],
            output="screen",
        ),

        Node(
            package="cake_dispenser_control",
            executable="frosting",
            parameters=[settings, {"use_sim_time": True}],
            output="screen",
        ),

        Node(
            package="cake_dispenser_control",
            executable="scene",
            parameters=[
                PathJoinSubstitution([share, "config", "scene.yaml"]),
                {"use_sim_time": True},
            ],
            output="screen",
        ),
        Node(
            package="cake_dispenser_control",
            executable="synthetic_camera",
            parameters=[PathJoinSubstitution([share, "config", "scene.yaml"]),
                        {"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("cv")),
            output="screen",
        ),
        Node(
            package="cake_moveit",
            executable="detect_cake",
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("cv")),
            output="screen",
        ),
    ])
