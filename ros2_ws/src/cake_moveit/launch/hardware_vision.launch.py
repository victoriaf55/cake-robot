"""Physical D435i, calibrated mount TF, cake detector, and nozzle TF."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Start the physical D435i, calibrated frame transforms, and cake detector.
def generate_launch_description():
    camera_launch = PathJoinSubstitution([
        FindPackageShare("project_cameras"), "launch", "realsense.launch.py"])
    required_mount = ["camera_x", "camera_y", "camera_z",
                      "camera_roll", "camera_pitch", "camera_yaw"]
    declarations = [DeclareLaunchArgument(name) for name in required_mount]
    declarations += [
        DeclareLaunchArgument("depth_profile", default_value="848x480x30"),
        DeclareLaunchArgument("initial_reset", default_value="false"),
    ]
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        launch_arguments={
            "model": "d435i",
            "parent_frame": "base_link",
            "x": LaunchConfiguration("camera_x"),
            "y": LaunchConfiguration("camera_y"),
            "z": LaunchConfiguration("camera_z"),
            "roll": LaunchConfiguration("camera_roll"),
            "pitch": LaunchConfiguration("camera_pitch"),
            "yaw": LaunchConfiguration("camera_yaw"),
            "depth_profile": LaunchConfiguration("depth_profile"),
            "initial_reset": LaunchConfiguration("initial_reset"),
        }.items(),
    )
    # These defaults must match the measured dispenser mount and hardware.yaml.
    mount_tf = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="dispenser_mount_tf", output="log",
        arguments=[
            "--x", "0.080", "--y", "0", "--z", "0.130",
            "--roll", "0", "--pitch", "-1.57079632679", "--yaw", "0",
            "--frame-id", "end_effector_link",
            "--child-frame-id", "dispenser_shell_link",
        ],
    )
    nozzle_tf = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="dispenser_nozzle_tf", output="log",
        arguments=[
            "--x", "0.00525", "--y", "0", "--z", "0",
            "--roll", "3.14159265359", "--pitch", "0", "--yaw", "0",
            "--frame-id", "dispenser_shell_link",
            "--child-frame-id", "dispenser_nozzle_tip",
        ],
    )
    detector = Node(
        package="cake_moveit", executable="detect_cake",
        parameters=[{"use_sim_time": False}], output="screen")
    return LaunchDescription([
        *declarations, camera, mount_tf, nozzle_tf, detector,
    ])
