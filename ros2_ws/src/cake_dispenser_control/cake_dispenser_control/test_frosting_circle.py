"""Plan or execute a small nozzle circle. Does not command dispensing."""

import copy
import math
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def wait(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError("Request timed out")
    return future.result()


def main():
    rclpy.init()
    node = Node("dispenser_circle_test")
    node.declare_parameter("execute", False)
    node.declare_parameter("dispense", False)
    node.declare_parameter("motor_rpm", 2.0)

    rpm = float(node.get_parameter("motor_rpm").value)
    if not math.isfinite(rpm) or not 0 < rpm <= 5:
        raise ValueError("For this test, motor_rpm must be above 0 and at most 5")

    dispensing = [False]
    motor_pub = node.create_publisher(Float64, "/dispenser/motor_rpm", 10)
    stop_client = node.create_client(Trigger, "/dispenser/stop")

    def heartbeat():
        motor_pub.publish(Float64(data=rpm if dispensing[0] else 0.0))

    motor_timer = node.create_timer(0.05, heartbeat)

    buffer = Buffer()
    listener = TransformListener(buffer, node)
    state = [None]

    def receive_state(msg):
        state[0] = msg

    subscription = node.create_subscription(
        JointState, "/joint_states", receive_state, 10
    )
    client = node.create_client(GetCartesianPath, "/compute_cartesian_path")
    action = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
    goal_handle = None
    finished = False

    try:
        if not client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError("Cartesian planning service unavailable")

        deadline = time.monotonic() + 15.0
        transform = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                candidate = buffer.lookup_transform(
                    "base_link", "dispenser_nozzle_tip", Time()
                )
                if state[0] is not None:
                    transform = candidate
                    break
            except TransformException:
                pass

        if transform is None:
            raise RuntimeError("Nozzle transform or joint state unavailable")

        request = GetCartesianPath.Request()
        request.header.frame_id = "base_link"
        request.group_name = "arm"
        request.link_name = "dispenser_nozzle_tip"
        request.start_state.joint_state.name = list(state[0].name)
        request.start_state.joint_state.position = list(state[0].position)
        request.start_state.is_diff = True
        request.max_step = 0.001
        request.jump_threshold = 0.0
        request.revolute_jump_threshold = 0.2
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = 0.05
        request.max_acceleration_scaling_factor = 0.05
        request.cartesian_speed_limited_link = "dispenser_nozzle_tip"
        request.max_cartesian_speed = 0.005

        start = transform.transform.translation
        radius = 0.010

        # Start exactly at the current nozzle position.
        # Circle center is 10 mm farther along base +X.
        for i in range(1, 65):
            angle = 2.0 * math.pi * i / 64
            pose = Pose()
            pose.position.x = start.x + radius * (1.0 - math.cos(angle))
            pose.position.y = start.y + radius * math.sin(angle)
            pose.position.z = start.z
            pose.orientation = copy.deepcopy(transform.transform.rotation)
            request.waypoints.append(pose)

        response = wait(node, client.call_async(request), 30.0)
        node.get_logger().info(
            f"Path fraction: {response.fraction:.1%}; "
            f"error code: {response.error_code.val}"
        )

        if response.error_code.val != 1 or response.fraction < 0.999999:
            raise RuntimeError("Full collision-checked circle was not planned")

        points = response.solution.joint_trajectory.points
        if len(points) < 2:
            raise RuntimeError("Trajectory contains too few points")

        times = [
            p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            for p in points
        ]
        if any(b <= a for a, b in zip(times, times[1:])):
            raise RuntimeError("Trajectory timing is not strictly increasing")

        node.get_logger().info(
            f"Circle planned: {len(points)} points, "
            f"{times[-1]:.2f} seconds"
        )

        if not node.get_parameter("execute").value:
            node.get_logger().info("Planning only; no movement or dispensing")
            return

        if not action.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory execution action unavailable")

        if node.get_parameter("dispense").value:
            if not stop_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError("Dispenser stop service unavailable")

            current = state[0]
            index = current.name.index("dispenser_plate_joint")
            remaining = 0.057 - current.position[index]

            # Uses the current provisional 8 mm/rev, direct-drive settings.
            required = rpm * 0.008 / 60.0 * times[-1]
            if remaining < required + 0.001:
                raise RuntimeError("Not enough plate travel; retract before this test")

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        goal_handle = wait(node, action.send_goal_async(goal), 10.0)
        if not goal_handle.accepted:
            raise RuntimeError("Execution goal rejected")

        dispensing[0] = bool(node.get_parameter("dispense").value)
        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.1)

        if not result_future.done():
            raise RuntimeError("Execution interrupted")

        outcome = result_future.result()
        finished = True
        if outcome.status != 4 or outcome.result.error_code.val != 1:
            raise RuntimeError("Circle execution failed")

        node.get_logger().info("Circle completed; stopping dispensing")

    finally:
        dispensing[0] = False
        heartbeat()
        if rclpy.ok() and stop_client.service_is_ready():
            try:
                wait(node, stop_client.call_async(Trigger.Request()), 3.0)
            except Exception:
                pass

        if goal_handle is not None and not finished and rclpy.ok():
            try:
                wait(node, goal_handle.cancel_goal_async(), 5.0)
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
