"""MoveIt planning for the dispenser nozzle; Gazebo runs separately."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from cake_dispenser_control.gazebo_model import prepare_model
from cake_dispenser_control.planning_model import add_planning_geometry


def generate_launch_description():
    share = get_package_share_directory("cake_dispenser_description")

    model = os.path.join(
        share, "robots", "cake_robot_sim.urdf.xacro"
    )
    semantic = os.path.join(
        share, "config", "cake_robot.srdf"
    )
    controllers = os.path.join(
        share, "config", "gazebo_controllers.yaml"
    )

    config = (
        MoveItConfigsBuilder(
            "gen3_lite_gen3_lite_2f",
            package_name="kinova_gen3_lite_moveit_config",
        )
        .robot_description(
            file_path=model,
            mappings={
                "sim_gazebo": "true",
                "use_fake_hardware": "false",
                "simulation_controllers": controllers,
            },
        )
        .robot_description_semantic(file_path=semantic)
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .planning_scene_monitor(
            publish_robot_description=False,
            publish_robot_description_semantic=True,
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
        )
        .to_moveit_configs()
    )

    config.robot_description["robot_description"] = prepare_model(
        config.robot_description["robot_description"]
    )


    urdf, srdf = add_planning_geometry(
        config.robot_description["robot_description"],
        config.robot_description_semantic["robot_description_semantic"],
    )
    config.robot_description["robot_description"] = urdf
    config.robot_description_semantic["robot_description_semantic"] = srdf

    return LaunchDescription([
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[
                config.to_dict(),
                {
                    "use_sim_time": True,
                    "allow_trajectory_execution": True,
                    "monitor_dynamics": False,
                },
            ],
            output="screen",
        ),
    ])
