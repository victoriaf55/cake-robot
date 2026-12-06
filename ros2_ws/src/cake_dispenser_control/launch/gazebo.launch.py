"""Gazebo arm and dispenser setup; no drawing commands are sent."""

import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from cake_dispenser_control.gazebo_model import prepare_model


def generate_launch_description():
    description_share = get_package_share_directory("cake_dispenser_description")
    kortex_share = get_package_share_directory("kortex_description")
    gazebo_share = get_package_share_directory("ros_gz_sim")

    control_share = get_package_share_directory("cake_dispenser_control")
    with open(os.path.join(control_share, "config", "scene.yaml")) as stream:
        scene = yaml.safe_load(stream)["/**"]["ros__parameters"]
    base_height = float(scene["gazebo_base_height_m"])

    controllers = os.path.join(
        description_share, "config", "gazebo_controllers.yaml"
    )
    model_file = os.path.join(
        description_share, "robots", "cake_robot_sim.urdf.xacro"
    )

    expanded = xacro.process_file(
        model_file,
        mappings={
            "sim_gazebo": "true",
            "use_fake_hardware": "false",
            "simulation_controllers": controllers,
        },
    ).toxml()
    description = prepare_model(expanded)

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": ParameterValue(description, value_type=str),
            "use_sim_time": True,
        }],
        output="screen",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args":
                "-r -v 3 empty.sdf "
                "--physics-engine gz-physics-bullet-featherstone-plugin"
        }.items(),
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-string", description,
            "-name", "cake_robot",
            "-allow_renaming", "false",
            "-z", str(base_height),
        ],
        output="screen",
    )

    def controller(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                name,
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "120",
            ],
            output="screen",
        )

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[
                controller("joint_state_broadcaster"),
                controller("joint_trajectory_controller"),
                controller("gen3_lite_2f_gripper_controller"),
                controller("dispenser_plate_controller"),
            ],
        )
    )

    return LaunchDescription([
        AppendEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH", os.path.dirname(description_share)
        ),
        AppendEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH", os.path.dirname(kortex_share)
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
            output="screen",
        ),
        state_publisher,
        gazebo,
        start_controllers,
        spawn,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=[
                "-d", os.path.join(description_share, "config", "frosting.rviz")
            ],
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
    ])
