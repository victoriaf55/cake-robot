from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution([
        FindPackageShare("cake_dispenser_description"),
        "urdf",
        "cake_robot.urdf.xacro",
    ])

    description = ParameterValue(
        Command([
            "xacro ", model,
            " use_fake_hardware:=true",
            " dispenser_xyz:='", LaunchConfiguration("dispenser_xyz"), "'",
            " dispenser_rpy:='", LaunchConfiguration("dispenser_rpy"), "'",
            " nozzle_xyz:='", LaunchConfiguration("nozzle_xyz"), "'",
        ]),
        value_type=str,
    )

    clock = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("dispenser_xyz", default_value="0.080 0 0.130"),
        DeclareLaunchArgument(
            "dispenser_rpy", default_value="0 -1.57079632679 0"
        ),
        DeclareLaunchArgument("nozzle_xyz", default_value="0.00525 0 0"),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": clock}],
            output="screen",
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[{
                "use_sim_time": clock,
                "zeros.right_finger_bottom_joint": 0.529958,
                "zeros.dispenser_plate_joint": 0.0,
                "source_list": ["/dispenser/joint_states"],
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([
                FindPackageShare("cake_dispenser_description"),
                "config", "frosting.rviz",
            ]), "-f", "world"],
            parameters=[{"use_sim_time": clock}],
        ),
    ])
