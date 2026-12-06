"""Small simulated arm-motion test targeting the actual nozzle frame."""

import threading
import time

import rclpy
from geometry_msgs.msg import Pose
from pymoveit2 import MoveIt2
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    rclpy.init()
    node = Node("dispenser_drawing_pose_test")
    node.declare_parameter("execute", False)

    moveit = MoveIt2(
        node=node,
        joint_names=[f"joint_{i}" for i in range(1, 7)],
        base_link_name="base_link",
        end_effector_name="dispenser_nozzle_tip",
        group_name="arm",
        callback_group=ReentrantCallbackGroup(),
    )

    buffer = Buffer()
    listener = TransformListener(buffer, node)

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    try:
        deadline = time.monotonic() + 15.0
        transform = None

        while time.monotonic() < deadline:
            try:
                candidate = buffer.lookup_transform(
                    "base_link", "dispenser_nozzle_tip", Time()
                )
                if moveit.compute_fk() is not None:
                    transform = candidate
                    break
            except TransformException:
                pass
            time.sleep(0.1)

        if transform is None:
            raise RuntimeError("Nozzle TF or MoveIt state was not ready")

        pose = Pose()
        pose.position.x = 0.30
        pose.position.y = 0.0
        pose.position.z = 0.40
        # Nozzle local +Z points downward in base_link.
        pose.orientation.x = 1.0
        pose.orientation.y = 0.0
        pose.orientation.z = 0.0
        pose.orientation.w = 0.0

        moveit.max_velocity = 0.05
        moveit.max_acceleration = 0.05

        node.get_logger().info(
            f"Planning nozzle target: "
            f"{pose.position.x:.3f}, {pose.position.y:.3f}, "
            f"{pose.position.z:.3f} m"
        )

        trajectory = moveit.plan(
            pose=pose,
            cartesian=False,
        )

        if trajectory is None:
            raise RuntimeError("Pose-goal path could not be planned")

        node.get_logger().info("Pose-goal plan found; intermediate motion may curve")

        if node.get_parameter("execute").value:
            moveit.execute(trajectory)
            if not moveit.wait_until_executed():
                raise RuntimeError("Trajectory execution failed")
            node.get_logger().info("Movement completed")
        else:
            node.get_logger().info("Planning only; no movement commanded")

    finally:
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
